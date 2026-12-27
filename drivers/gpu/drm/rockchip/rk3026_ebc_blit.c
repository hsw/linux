// SPDX-License-Identifier: GPL-2.0
/*
 * Rockchip RK3026 EBC: 32- and 16-bit RGB and 8-bit grey to the panel's
 * packed 4bpp grey.
 *
 * Every plane and mxcfb update converts its damage here, under @image_lock,
 * so this loop is most of the CPU time of a refresh. It is a pure function
 * of the source rows; rk3026_ebc_blit() in rk3026_ebc.c widens the
 * clip and passes the target image.
 *
 * rk3026_ebc_blit_rows() takes the DRM format of the source and converts
 * its rows with a loop of that format. For XRGB8888 the grey is the BT.601
 * luma, (77 R + 150 G + 29 B) / 256 rounded down, and the nibble is its
 * top four bits: the same few operations for every pixel, with no test of
 * the content, so every page costs the same. ARGB8888 takes the same rows,
 * XBGR8888 and ABGR8888 the same with the weights of R and B exchanged:
 * a colour gives the same nibble in all four, at the same cost. The alpha
 * byte is ignored: the plane has nothing below it, and a premultiplied
 * colour without its alpha is that colour over black.
 *
 * RGB565 and BGR565 take the luma straight from the 5-, 6- and 5-bit
 * fields with the BT.601 weights scaled to them (EBC_565_WR, EBC_565_WG,
 * EBC_565_WB), two pixels per 32-bit word: no expansion to 8 bits, no
 * table. The nibble is the one the colour expanded by bit replication
 * gets in XRGB8888, or one level off it for 852 of the 65536 values.
 *
 * With CONFIG_DRM_RK3026_EBC_NEON, rk3026_ebc_blit_convert() runs the NEON
 * rows of rk3026_ebc_blit_neon.c instead where it can, and these rows
 * everywhere else.
 *
 * For R8 sources (one grey byte per pixel) each grey is rounded to the
 * nearest of the panel's 16 levels (rk3026_ebc_grey_level()), so the greys
 * k * 17 that a 16-level dither emits stay exactly level k. The rows
 * compute the level, four pixels per 32-bit word or 32 per NEON step, with
 * no table and no division.
 *
 * C8 sources (one palette index per pixel) take rk3026_ebc_blit_c8_rows():
 * each index goes through a 256-entry table of levels, one
 * rk3026_ebc_palette_level() an entry of the palette.
 */

#include <linux/build_bug.h>
#include <linux/compiler.h>
#include <linux/export.h>
#include <linux/minmax.h>
#include <linux/prefetch.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#include <drm/drm_fourcc.h>

#include <kunit/visibility.h>

#if IS_ENABLED(CONFIG_DRM_RK3026_EBC_NEON)
#include <asm/neon.h>
#include <asm/simd.h>
#endif

#include "rk3026_ebc.h"
#include "rk3026_ebc_blit_neon.h"

static_assert(EBC_NEON_XRGB8888 == DRM_FORMAT_XRGB8888);
static_assert(EBC_NEON_ARGB8888 == DRM_FORMAT_ARGB8888);
static_assert(EBC_NEON_XBGR8888 == DRM_FORMAT_XBGR8888);
static_assert(EBC_NEON_ABGR8888 == DRM_FORMAT_ABGR8888);
static_assert(EBC_NEON_RGB565 == DRM_FORMAT_RGB565);
static_assert(EBC_NEON_BGR565 == DRM_FORMAT_BGR565);
static_assert(EBC_NEON_R8 == DRM_FORMAT_R8);

/*
 * The BT.601 weights of the two outer bytes of a 32-bit pixel, for
 * ebc_luma_k(): EBC_LUMA_XRGB for R in bits 23:16 (XRGB8888, ARGB8888),
 * EBC_LUMA_XBGR for R in bits 7:0 (XBGR8888, ABGR8888).
 */
#define EBC_LUMA_XRGB	(0x001d004d - 0x9600)
#define EBC_LUMA_XBGR	(0x004d001d - 0x9600)

/*
 * The luma of one XRGB8888 pixel @p in bits 31:24 with @k = EBC_LUMA_XRGB,
 * so its nibble is in bits 31:28. With a = @p & 0x00ff00ff (R << 16 | B),
 * a * 0x001d004d holds 77 R + 29 B in the high half (29 R leaves at bit
 * 32) and 77 B < 2^16 in the low half, and (@p & 0xff00) * 0x9600 adds
 * 150 G to the high half: the high half is the sum, and the low half
 * cannot carry into it. a * (0x001d004d - 0x9600) + @p * 0x9600 is the
 * same mod 2^32 with one mask less: @p * 0x9600 adds the 150 R << 24 and
 * 150 B << 8 that a * -0x9600 takes away, and the X byte leaves at bit 32.
 *
 * In an XBGR8888 pixel a is B << 16 | R, and @k = EBC_LUMA_XBGR swaps the
 * two weights: 77 R + 29 B again in the high half, 29 R < 2^16 in the low
 * one. The sum, and so the luma, is that of the same colour in XRGB8888,
 * at the same cost.
 */
static __always_inline u32 ebc_luma_k(u32 p, u32 k)
{
	return (p & 0x00ff00ff) * k + p * 0x9600;
}

/* Two pixels into one byte, @p0 in the low nibble; @k as for ebc_luma_k(). */
static __always_inline u32 ebc_pack2(u32 p0, u32 p1, u32 k)
{
	return (ebc_luma_k(p0, k) >> 28) | ((ebc_luma_k(p1, k) >> 24) & 0xf0);
}

/*
 * The 32-bit rows, @k as for ebc_luma_k(): four pixels per 16-bit store,
 * with the source prefetched 128 bytes ahead (twice per 32-byte cache
 * line); a row's last two pixels, if any, go into one byte. Four pixels,
 * not eight: a body of eight pixels spills registers at -Os on 32-bit ARM.
 */
static __always_inline void ebc_rgb32_rows(u8 *dst, const void *src,
					   unsigned int src_pitch, int x1,
					   int x2, int y1, int y2,
					   unsigned int width, u32 k)
{
	int y;

	for (y = y1; y < y2; y++) {
		const u8 *s = (const u8 *)src + (size_t)y * src_pitch + x1 * 4;
		u8 *d = dst + ((size_t)y * width + x1) / 2;
		int n = x2 - x1;

		for (; n >= 4; n -= 4, s += 16, d += 2) {
			prefetch(s + 128);
			put_unaligned_le16(ebc_pack2(get_unaligned_le32(s),
						     get_unaligned_le32(s + 4),
						     k) |
					   ebc_pack2(get_unaligned_le32(s + 8),
						     get_unaligned_le32(s + 12),
						     k) << 8,
					   d);
		}
		for (; n > 0; n -= 2, s += 8, d++)
			*d = ebc_pack2(get_unaligned_le32(s),
				       get_unaligned_le32(s + 4), k);
	}
}

/*
 * The nibbles of the two 16-bit pixels of @p, pixel 0 in the low half,
 * as one byte, pixel 0 in the low nibble: each half of @p split into its
 * fields in place, @wt weighing the field in bits 15:11, EBC_565_WG the
 * one in 10:5 and @wl the one in 4:0, so a multiply weighs a field of both
 * pixels. Each half's sum stays below 2^14 (EBC_565_SHIFT + 8 bits), so
 * neither carries into the other, and the high half's nibble is all of
 * bits 26 and up.
 */
static __always_inline u32 ebc_565_pack2(u32 p, u32 wt, u32 wl)
{
	u32 y = ((p >> 11) & 0x001f001f) * wt +
		((p >> 5) & 0x003f003f) * EBC_565_WG +
		(p & 0x001f001f) * wl;

	return ((y >> (EBC_565_SHIFT + 4)) & 0x0f) |
	       (y >> (EBC_565_SHIFT + 20)) << 4;
}

/*
 * One row of @n (even) 16-bit pixels from @s to @d, @wt and @wl as for
 * ebc_565_pack2(): four pixels per 16-bit store, with the source
 * prefetched 128 bytes ahead; the row's last two pixels, if any, into one
 * byte.
 */
static __always_inline void ebc_565_row(u8 *d, const u8 *s, int n, u32 wt,
					u32 wl)
{
	for (; n >= 4; n -= 4, s += 8, d += 2) {
		prefetch(s + 128);
		put_unaligned_le16(ebc_565_pack2(get_unaligned_le32(s), wt, wl) |
				   ebc_565_pack2(get_unaligned_le32(s + 4), wt,
						 wl) << 8,
				   d);
	}
	for (; n > 0; n -= 2, s += 4, d++)
		*d = ebc_565_pack2(get_unaligned_le32(s), wt, wl);
}

/*
 * A row of each field order, each a function of its own: inlined into the
 * row loop, the weights and the loop's own values outgrow the registers
 * at -Os and the 4-pixel body spills.
 */
static noinline void ebc_rgb565_row(u8 *d, const u8 *s, int n)
{
	ebc_565_row(d, s, n, EBC_565_WR, EBC_565_WB);
}

static noinline void ebc_bgr565_row(u8 *d, const u8 *s, int n)
{
	ebc_565_row(d, s, n, EBC_565_WB, EBC_565_WR);
}

/* The 16-bit rows: RGB565, or BGR565 with @bgr. */
static __always_inline void ebc_565_rows(u8 *dst, const void *src,
					 unsigned int src_pitch, int x1,
					 int x2, int y1, int y2,
					 unsigned int width, bool bgr)
{
	int y;

	for (y = y1; y < y2; y++) {
		const u8 *s = (const u8 *)src + (size_t)y * src_pitch + x1 * 2;
		u8 *d = dst + ((size_t)y * width + x1) / 2;

		if (bgr)
			ebc_bgr565_row(d, s, x2 - x1);
		else
			ebc_rgb565_row(d, s, x2 - x1);
	}
}

/* The luma of an XRGB8888 pixel, as ebc_luma_k() computes it. */
static __always_inline u32 ebc_luma(u32 p)
{
	return ebc_luma_k(p, EBC_LUMA_XRGB);
}

/*
 * The levels of the four 8-bit greys in @w, pixel 0 in the low byte, as
 * two packed bytes in bits 0 to 15, pixel 0 in the low nibble.
 * rk3026_ebc_grey_level() of two pixels at once, one in each 16-bit half:
 * g * 15 + 135 stays below 2^12, so the halves never carry into each other.
 */
static __always_inline u32 ebc_r8_pack4(u32 w)
{
	u32 even = w & 0x00ff00ff, odd = w >> 8 & 0x00ff00ff;

	even = even * 15 + 0x00870087;	/* levels in bits 8-11 and 24-27 */
	odd = odd * 15 + 0x00870087;
	even = (even >> 8 & 0x000f000f) | (odd >> 4 & 0x00f000f0);
	return (even | even >> 8) & 0xffff;
}

/*
 * The R8 rows, rk3026_ebc_grey_level() of each pixel: eight pixels per
 * 32-bit store from two 32-bit loads, with the source prefetched 128 bytes
 * ahead; a row's last 2 to 6 pixels two at a time.
 */
static __always_inline void ebc_r8_rows(u8 *dst, const void *src,
					unsigned int src_pitch, int x1, int x2,
					int y1, int y2, unsigned int width)
{
	int y;

	for (y = y1; y < y2; y++) {
		const u8 *s = (const u8 *)src + (size_t)y * src_pitch + x1;
		u8 *d = dst + ((size_t)y * width + x1) / 2;
		int n = x2 - x1;

		for (; n >= 8; n -= 8, s += 8, d += 4) {
			u32 lo = ebc_r8_pack4(get_unaligned_le32(s));
			u32 hi = ebc_r8_pack4(get_unaligned_le32(s + 4));

			prefetch(s + 128);
			put_unaligned_le32(lo | hi << 16, d);
		}
		for (; n > 0; n -= 2, s += 2, d++)
			*d = rk3026_ebc_grey_level(s[0]) |
			     rk3026_ebc_grey_level(s[1]) << 4;
	}
}

/**
 * rk3026_ebc_blit_rows - convert rows to packed 4bpp grey
 * @dst: target image, @width / 2 bytes per row, low nibble first
 * @src: source, top-left of the whole framebuffer
 * @src_pitch: source stride in bytes
 * @format: source format: DRM_FORMAT_XRGB8888, DRM_FORMAT_ARGB8888,
 *	DRM_FORMAT_XBGR8888, DRM_FORMAT_ABGR8888, DRM_FORMAT_RGB565,
 *	DRM_FORMAT_BGR565 or DRM_FORMAT_R8
 * @x1: first column, even
 * @x2: end column, even, at most @width, above @x1
 * @y1: first row
 * @y2: end row, above @y1
 * @width: image width in pixels
 *
 * Writes bytes @x1 / 2 to @x2 / 2 of rows @y1 to @y2 of @dst, nothing else:
 * the top four bits of the luma of a 32-bit pixel, alpha ignored, or of a
 * 16-bit one from its fields, the rk3026_ebc_grey_level() of an R8 one.
 * Any other format writes nothing.
 */
void rk3026_ebc_blit_rows(u8 *dst, const void *src, unsigned int src_pitch,
			  u32 format, int x1, int x2, int y1, int y2,
			  unsigned int width)
{
	switch (format) {
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_ARGB8888:
		ebc_rgb32_rows(dst, src, src_pitch, x1, x2, y1, y2, width,
			       EBC_LUMA_XRGB);
		break;
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888:
		ebc_rgb32_rows(dst, src, src_pitch, x1, x2, y1, y2, width,
			       EBC_LUMA_XBGR);
		break;
	case DRM_FORMAT_RGB565:
		ebc_565_rows(dst, src, src_pitch, x1, x2, y1, y2, width, false);
		break;
	case DRM_FORMAT_BGR565:
		ebc_565_rows(dst, src, src_pitch, x1, x2, y1, y2, width, true);
		break;
	case DRM_FORMAT_R8:
		ebc_r8_rows(dst, src, src_pitch, x1, x2, y1, y2, width);
		break;
	}
}
EXPORT_SYMBOL_IF_KUNIT(rk3026_ebc_blit_rows);

#if IS_ENABLED(CONFIG_DRM_RK3026_EBC_NEON)
/*
 * Rows per kernel-mode NEON section. A section disables preemption and
 * softirqs; 64 full rows of a 1448x1072 panel take about 0.5 ms on a
 * Cortex-A9 at 600 MHz.
 */
#define EBC_NEON_BAND_ROWS	64

/* Exported here: rk3026_ebc_blit_neon.c includes no kernel header. */
EXPORT_SYMBOL_IF_KUNIT(rk3026_ebc_blit_rows_neon);

/* The NEON rows are built in and this CPU can run them. */
static bool ebc_neon_cpu(void)
{
	return cpu_has_neon();
}

/*
 * The NEON rows of @format on the clip, one band of rows per section, if
 * NEON may run here and the clip holds at least one 16-pixel block; else
 * false and nothing written.
 */
static bool ebc_neon_bands(u8 *dst, const void *src, unsigned int src_pitch,
			   u32 format, int x1, int x2, int y1, int y2,
			   unsigned int width)
{
	int y;

	if (x2 - x1 < 16 || !ebc_neon_cpu() || !may_use_simd())
		return false;

	for (y = y1; y < y2; y += EBC_NEON_BAND_ROWS) {
		int end = min(y + EBC_NEON_BAND_ROWS, y2);

		scoped_ksimd()
			rk3026_ebc_blit_rows_neon(dst, src, src_pitch, format,
						  x1, x2, y, end, width);
	}
	return true;
}
#else
static bool ebc_neon_cpu(void)
{
	return false;
}

static bool ebc_neon_bands(u8 *dst, const void *src, unsigned int src_pitch,
			   u32 format, int x1, int x2, int y1, int y2,
			   unsigned int width)
{
	return false;
}
#endif

/**
 * rk3026_ebc_blit_convert - convert rows, with NEON if it can
 * @dst: target image, @width / 2 bytes per row, low nibble first
 * @src: source, top-left of the whole framebuffer
 * @src_pitch: source stride in bytes
 * @format: source format, as for rk3026_ebc_blit_rows()
 * @x1: first column, even
 * @x2: end column, even, at most @width, above @x1
 * @y1: first row
 * @y2: end row, above @y1
 * @width: image width in pixels
 *
 * rk3026_ebc_blit_rows_neon() when the driver has it, the CPU has NEON,
 * may_use_simd() allows it and the clip is at least 16 pixels wide;
 * rk3026_ebc_blit_rows() otherwise. Both write the same bytes, so the
 * choice only changes the time.
 *
 * Returns true if the NEON rows ran. For KUnit, which checks the choice;
 * a caller needs no answer. A format without rows (only KUnit's) writes
 * nothing but may return true.
 */
bool rk3026_ebc_blit_convert(u8 *dst, const void *src, unsigned int src_pitch,
			     u32 format, int x1, int x2, int y1, int y2,
			     unsigned int width)
{
	if (ebc_neon_bands(dst, src, src_pitch, format, x1, x2, y1, y2, width))
		return true;
	rk3026_ebc_blit_rows(dst, src, src_pitch, format, x1, x2, y1, y2,
			     width);
	return false;
}
EXPORT_SYMBOL_IF_KUNIT(rk3026_ebc_blit_convert);

/* Two C8 pixels at @s into one byte through @levels, @s[0] low. */
static __always_inline u32 ebc_c8_pack2(const u8 *levels, const u8 *s)
{
	return levels[s[0]] | levels[s[1]] << 4;
}

/**
 * rk3026_ebc_blit_c8_rows - convert C8 rows to packed 4bpp grey
 * @dst: target image, @width / 2 bytes per row, low nibble first
 * @src: C8 source, one palette index per pixel, top-left of the framebuffer
 * @src_pitch: source stride in bytes
 * @x1: first column, even
 * @x2: end column, even, at most @width, above @x1
 * @y1: first row
 * @y2: end row, above @y1
 * @width: image width in pixels
 * @levels: EBC_PALETTE_SIZE levels of 0 to 15, one per index
 *
 * Writes bytes @x1 / 2 to @x2 / 2 of rows @y1 to @y2 of @dst, nothing else.
 *
 * Eight pixels per 32-bit store, with the source prefetched 128 bytes
 * ahead; a row's last 2 to 6 pixels two at a time.
 */
void rk3026_ebc_blit_c8_rows(u8 *dst, const void *src, unsigned int src_pitch,
			     int x1, int x2, int y1, int y2,
			     unsigned int width, const u8 *levels)
{
	int y;

	for (y = y1; y < y2; y++) {
		const u8 *s = (const u8 *)src + (size_t)y * src_pitch + x1;
		u8 *d = dst + ((size_t)y * width + x1) / 2;
		int n = x2 - x1;

		for (; n >= 8; n -= 8, s += 8, d += 4) {
			prefetch(s + 128);
			put_unaligned_le32(ebc_c8_pack2(levels, s) |
					   ebc_c8_pack2(levels, s + 2) << 8 |
					   ebc_c8_pack2(levels, s + 4) << 16 |
					   ebc_c8_pack2(levels, s + 6) << 24,
					   d);
		}
		for (; n > 0; n -= 2, s += 2, d++)
			*d = ebc_c8_pack2(levels, s);
	}
}
EXPORT_SYMBOL_IF_KUNIT(rk3026_ebc_blit_c8_rows);

/**
 * rk3026_ebc_palette_level - the level of a C8 palette entry
 * @red: red of the entry, 16 bits
 * @green: green of the entry, 16 bits
 * @blue: blue of the entry, 16 bits
 *
 * The entry is taken at 8 bits a component, the top byte of each 16-bit
 * value, its grey is the luma of the XRGB8888 conversion, and
 * rk3026_ebc_grey_level() rounds that grey to the nearest level. An index
 * thus shows as its colour would in XRGB8888, but rounded rather than cut
 * to the top four bits, and a grey ramp, entry i = i * 0x101 as
 * drm_crtc_fill_palette_8() fills it or i << 8 as the legacy gamma table
 * starts, gives the levels of R8.
 *
 * Returns the level, 0 to 15.
 */
u8 rk3026_ebc_palette_level(u16 red, u16 green, u16 blue)
{
	u32 p = (red >> 8) << 16 | (green >> 8) << 8 | blue >> 8;

	return rk3026_ebc_grey_level(ebc_luma(p) >> 24);
}
EXPORT_SYMBOL_IF_KUNIT(rk3026_ebc_palette_level);

/**
 * rk3026_ebc_blit_impl - the XRGB8888 conversion rk3026_ebc_blit() runs
 *
 * For the probe line and debugfs "timing", so a measured blit time says
 * which loop it is from. The other 32-bit formats, the 16-bit ones and R8
 * take NEON under the same conditions; C8 always takes the scalar table
 * rows (rk3026_ebc_blit_c8_rows()), whatever this says.
 *
 * Returns "neon" if rk3026_ebc_blit_convert() takes the NEON rows for a
 * clip of 16 pixels or more in process context, else "scalar".
 */
const char *rk3026_ebc_blit_impl(void)
{
	return ebc_neon_cpu() ? "neon" : "scalar";
}
EXPORT_SYMBOL_IF_KUNIT(rk3026_ebc_blit_impl);
