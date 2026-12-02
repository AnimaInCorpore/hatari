/*
 * Software port of crt-easymode for Hatari's portable SDL renderer.
 *
 * The reference shader is CRT Shader by EasyMode, distributed under the GPL
 * in libretro/slang-shaders.  This implementation keeps its useful low-res
 * CRT stages: input gamma/dilation, sharp horizontal reconstruction, adaptive
 * scanline beam, RGB aperture grille, output gamma and brightness boost.
 *
 * Like the Hyllian pass it runs at the output resolution: the scanlines are
 * gaps between the video lines and the mask is one output pixel wide.  The
 * emulated raster is read in video pixels and lines (a raster the converter
 * zoomed with nScreenZoomX/Y is read one zoomed pixel per video pixel), and
 * the caller says how the monitor shows a line (one or two scanlines, or
 * interlaced without gaps).  The status bar is drawn by screen.c.
 *
 * As in crt_hyllian.c, only changed video lines are reconstructed and only
 * the output rows they reach are drawn; the arithmetic is fixed point, the
 * scanline weight of a row is averaged over its height, and the output table
 * holds the mask, gamma and boost.
 */
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "crt_easymode.h"

#define EASYMODE_GAMMA_INPUT        2.0f
#define EASYMODE_GAMMA_OUTPUT       1.8f
#define EASYMODE_DILATION           1.0f
#define EASYMODE_SHARPNESS_H        0.5f
#define EASYMODE_MASK_STRENGTH      0.30f
#define EASYMODE_SCANLINE_STRENGTH  1.0f
#define EASYMODE_BEAM_WIDTH         1.5f
#define EASYMODE_BRIGHT_MIN         0.35f
#define EASYMODE_BRIGHT_MAX         0.65f
#define EASYMODE_BRIGHT_BOOST       1.2f

#define LIN_BITS        14
#define LIN_MAX         ((1 << LIN_BITS) - 1)
#define FRAC_BITS       8
#define SCALE_BITS      16
#define ROW_SAMPLES     16

typedef struct {
	uint16_t c[3];      /* linear R, G, B */
	uint16_t bright;    /* how much of the gap it fills, 0..256 */
} lpix_t;

static uint16_t input_lut[256];
static uint8_t out_lit[LIN_MAX + 1], out_dim[LIN_MAX + 1];

/* Geometry, rebuilt when a dimension changes. */
static struct {
	int dst_width, dst_height;
	int src_width, src_height;
	int zoom_x, zoom_y;
	int scans_per_line;
	int columns, lines;
	int *taps;          /* left video column per output column */
	uint16_t *frac;     /* sharpened position between it and the next, FRAC_BITS */
	int *rows;          /* video line per output row */
	uint32_t *weight;   /* scanline weight per output row, SCALE_BITS */
	lpix_t *line_px;    /* reconstructed lines: lines x dst_width */
	uint16_t *filtered; /* one filtered video line: columns x 3 */
	uint32_t *seen;     /* the video pixels last reconstructed: lines x columns */
	uint8_t *dirty;     /* per line: changed in this call */
	bool valid;
} geo;

static void init_luts(void)
{
	static bool ready;
	const float dim = 1.0f - EASYMODE_MASK_STRENGTH;
	int i;

	if (ready)
		return;

	/* EasyMode's dilation col * mix(1, col, DILATION), then its input
	 * gamma, which the dilation reduces. */
	for (i = 0; i < 256; ++i) {
		const float value = (float)i / 255.0f;
		const float dilated = value * (1.0f + (value - 1.0f) * EASYMODE_DILATION);

		input_lut[i] = (uint16_t)(powf(dilated, EASYMODE_GAMMA_INPUT /
		                               (EASYMODE_DILATION + 1.0f)) * LIN_MAX + 0.5f);
	}
	/* Output transfer and the SC1224-friendly brightness boost, with the
	 * grille's lit and dimmed channel. */
	for (i = 0; i <= LIN_MAX; ++i) {
		const float v = (float)i / LIN_MAX;
		float lit = powf(v, 1.0f / EASYMODE_GAMMA_OUTPUT) * EASYMODE_BRIGHT_BOOST;
		float dv = powf(v * dim, 1.0f / EASYMODE_GAMMA_OUTPUT) * EASYMODE_BRIGHT_BOOST;

		out_lit[i] = (uint8_t)((lit > 1.0f ? 1.0f : lit) * 255.0f + 0.5f);
		out_dim[i] = (uint8_t)((dv > 1.0f ? 1.0f : dv) * 255.0f + 0.5f);
	}
	ready = true;
}

static int clampi(int value, int low, int high)
{
	return value < low ? low : value > high ? high : value;
}

static void free_geometry(void)
{
	free(geo.taps);
	free(geo.frac);
	free(geo.rows);
	free(geo.weight);
	free(geo.line_px);
	free(geo.filtered);
	free(geo.seen);
	free(geo.dirty);
	memset(&geo, 0, sizeof(geo));
}

/* EasyMode's scanline: 1 - ((cos(2 pi y) + 1) / 2)^beam * strength, y in
 * scanlines, dark between scanlines and full at their centres. */
static float scanline_weight(float fy)
{
	const float phase = 0.5f + 0.5f * cosf(2.0f * 3.14159265f * (fy - 0.5f));

	return 1.0f - powf(1.0f - phase, EASYMODE_BEAM_WIDTH) * EASYMODE_SCANLINE_STRENGTH;
}

static bool update_geometry(int dst_width, int dst_height, int src_width,
                            int src_height, int zoom_x, int zoom_y,
                            int scans_per_line)
{
	const int repeat = scans_per_line > 0 ? scans_per_line : 1;
	int scans, x, y, s;

	if (geo.taps && geo.dst_width == dst_width && geo.dst_height == dst_height &&
	    geo.src_width == src_width && geo.src_height == src_height &&
	    geo.zoom_x == zoom_x && geo.zoom_y == zoom_y &&
	    geo.scans_per_line == scans_per_line)
		return true;

	free_geometry();
	geo.columns = src_width / zoom_x;
	geo.lines = src_height / zoom_y;
	if (geo.columns < 1 || geo.lines < 1)
		return false;

	geo.taps = malloc(sizeof(int) * dst_width);
	geo.frac = malloc(sizeof(uint16_t) * dst_width);
	geo.rows = malloc(sizeof(int) * dst_height);
	geo.weight = malloc(sizeof(uint32_t) * dst_height);
	geo.line_px = malloc(sizeof(lpix_t) * (size_t)dst_width * geo.lines);
	geo.filtered = malloc(sizeof(uint16_t) * 3 * geo.columns);
	geo.seen = malloc(sizeof(uint32_t) * (size_t)geo.columns * geo.lines);
	geo.dirty = malloc(geo.lines);
	if (!geo.taps || !geo.frac || !geo.rows || !geo.weight || !geo.line_px ||
	    !geo.filtered || !geo.seen || !geo.dirty) {
		free_geometry();
		return false;
	}

	/* Sharp interpolation between video pixel centres: the transition
	 * is narrowed by the horizontal sharpness. */
	for (x = 0; x < dst_width; ++x) {
		float fx = ((float)x + 0.5f) * geo.columns / dst_width - 0.5f;
		float base = floorf(fx);
		float t = ((fx - base) - 0.5f) / (1.0f - EASYMODE_SHARPNESS_H) + 0.5f;

		geo.taps[x] = clampi((int)base, 0, geo.columns - 1);
		if (geo.taps[x] >= geo.columns - 1 || (int)base < 0)
			t = 0.0f;
		t = t < 0.0f ? 0.0f : t > 1.0f ? 1.0f : t;
		geo.frac[x] = (uint16_t)lrintf(t * (1 << FRAC_BITS));
	}

	/* The scanline weight averaged over each output row (no beat between
	 * the rows and the scanlines); interlaced lines leave no gaps. */
	scans = geo.lines * repeat;
	for (y = 0; y < dst_height; ++y) {
		const float row = (float)scans / dst_height;
		const float fy = ((float)y + 0.5f) * row;
		float sum = 0.0f;

		geo.rows[y] = clampi((int)fy, 0, scans - 1) / repeat;
		for (s = 0; s < ROW_SAMPLES; ++s)
			sum += scanline_weight(fy + row * ((s + 0.5f) / ROW_SAMPLES - 0.5f));
		geo.weight[y] = scans_per_line > 0
			? (uint32_t)lrintf(sum / ROW_SAMPLES * (1 << SCALE_BITS))
			: 1u << SCALE_BITS;
	}

	geo.dst_width = dst_width;
	geo.dst_height = dst_height;
	geo.src_width = src_width;
	geo.src_height = src_height;
	geo.zoom_x = zoom_x;
	geo.zoom_y = zoom_y;
	geo.scans_per_line = scans_per_line;
	geo.valid = false;
	return true;
}

/* One video line: the small three-tap blur of the horizontal sharpness in
 * linear light, then interpolated to every output column. */
static void reconstruct_line(lpix_t *out, const uint32_t *seen)
{
	/* 0.16 * (1 - sharpness), in 1/256 */
	const int blur = (int)lrintf(0.16f * (1.0f - EASYMODE_SHARPNESS_H) * 256.0f);
	uint16_t *filtered = geo.filtered;
	const int lo = (int)lrintf(EASYMODE_BRIGHT_MIN * 256.0f);
	const int hi = (int)lrintf(EASYMODE_BRIGHT_MAX * 256.0f);
	int x, c, shift;

	for (x = 0; x < geo.columns; ++x) {
		const uint32_t left = seen[x > 0 ? x - 1 : 0];
		const uint32_t center = seen[x];
		const uint32_t right = seen[x < geo.columns - 1 ? x + 1 : x];

		for (c = 0, shift = 16; c < 3; ++c, shift -= 8)
			filtered[x * 3 + c] = (uint16_t)((input_lut[(center >> shift) & 255] * (256 - 2 * blur) +
			                       (input_lut[(left >> shift) & 255] +
			                        input_lut[(right >> shift) & 255]) * blur + 128) >> 8);
	}

	for (x = 0; x < geo.dst_width; ++x, ++out) {
		const uint16_t *a = filtered + geo.taps[x] * 3;
		const uint16_t *b = a + (geo.taps[x] < geo.columns - 1 ? 3 : 0);
		const int t = geo.frac[x];
		int max = 0, luma, bright;

		for (c = 0; c < 3; ++c) {
			const int v = a[c] + (((b[c] - a[c]) * t) >> FRAC_BITS);

			out->c[c] = (uint16_t)v;
			if (v > max)
				max = v;
		}
		/* Bright pixels fill more of the gap: the mean of the brightest
		 * channel and the luma, clamped, in 1/256. */
		luma = (out->c[0] * 13933 + out->c[1] * 46871 + out->c[2] * 4732) >> 16;
		bright = ((max + luma) * 128) >> LIN_BITS;
		out->bright = (uint16_t)clampi(bright, lo, hi);
	}
}

/* Output pixels from linear values (at most LIN_MAX) through the grille's
 * tables; dot 0, 1, 2 lights red, green, blue. */
static inline uint32_t pack(unsigned r, unsigned g, unsigned b, int dot)
{
	if (dot == 0)
		return (uint32_t)out_lit[r] << 16 | out_dim[g] << 8 | out_dim[b];
	if (dot == 1)
		return (uint32_t)out_dim[r] << 16 | out_lit[g] << 8 | out_dim[b];
	return (uint32_t)out_dim[r] << 16 | out_dim[g] << 8 | out_lit[b];
}

/* One output row: each pixel scaled by the row's scanline weight, filled
 * towards full by its brightness (the pixel's scale never exceeds 1). */
static void scan_row(uint32_t *out, const lpix_t *p, uint32_t weight, int width)
{
	const uint32_t gap = (1u << SCALE_BITS) - weight;
	int x = 0, dot;

	if (gap == 0) {
		for (; x + 3 <= width; )
			for (dot = 0; dot < 3; ++dot, ++x, ++p)
				out[x] = pack(p->c[0], p->c[1], p->c[2], dot);
		for (dot = 0; x < width; ++dot, ++x, ++p)
			out[x] = pack(p->c[0], p->c[1], p->c[2], dot);
		return;
	}
	for (; x + 3 <= width; ) {
		for (dot = 0; dot < 3; ++dot, ++x, ++p) {
			const uint32_t scale = weight + ((p->bright * gap) >> 8);

			out[x] = pack((p->c[0] * scale) >> SCALE_BITS,
			              (p->c[1] * scale) >> SCALE_BITS,
			              (p->c[2] * scale) >> SCALE_BITS, dot);
		}
	}
	for (dot = 0; x < width; ++dot, ++x, ++p) {
		const uint32_t scale = weight + ((p->bright * gap) >> 8);

		out[x] = pack((p->c[0] * scale) >> SCALE_BITS,
		              (p->c[1] * scale) >> SCALE_BITS,
		              (p->c[2] * scale) >> SCALE_BITS, dot);
	}
}

void CRT_EasyMode_Invalidate(void)
{
	geo.valid = false;
}

int CRT_EasyMode_Process(uint32_t *dst, int dst_width, int dst_height,
                         const uint32_t *src, int src_width, int src_height,
                         int src_pitch, int zoom_x, int zoom_y,
                         int scans_per_line, int *first_row, int *last_row)
{
	int x, y, line, first = -1, last = -1;

	*first_row = *last_row = -1;
	if (dst_width < 1 || dst_height < 1)
		return 0;
	if (zoom_x < 1)
		zoom_x = 1;
	if (zoom_y < 1)
		zoom_y = 1;

	init_luts();
	if (!update_geometry(dst_width, dst_height, src_width, src_height,
	                     zoom_x, zoom_y, scans_per_line))
		return 0;

	for (line = 0; line < geo.lines; ++line) {
		const uint32_t *row = (const uint32_t *)((const unsigned char *)src +
		                      (size_t)line * zoom_y * src_pitch);
		uint32_t *seen = geo.seen + (size_t)line * geo.columns;
		bool changed = !geo.valid;

		for (x = 0; x < geo.columns; ++x) {
			const uint32_t p = row[x * zoom_x] & 0xffffff;

			if (seen[x] != p) {
				seen[x] = p;
				changed = true;
			}
		}
		geo.dirty[line] = changed;
		if (changed)
			reconstruct_line(geo.line_px + (size_t)line * dst_width, seen);
	}

	for (y = 0; y < dst_height; ++y) {
		const lpix_t *p = geo.line_px + (size_t)geo.rows[y] * dst_width;
		const uint32_t weight = geo.weight[y];
		uint32_t *out = dst + (size_t)y * dst_width;

		if (geo.valid && !geo.dirty[geo.rows[y]])
			continue;
		if (first < 0)
			first = y;
		last = y;

		scan_row(out, p, weight, dst_width);
	}

	geo.valid = true;
	*first_row = first;
	*last_row = last;
	return first >= 0;
}
