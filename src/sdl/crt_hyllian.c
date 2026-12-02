/*
 * Software crt-hyllian pass for Hatari's portable SDL renderer.
 *
 * The reference shader is Hyllian's CRT shader, distributed by
 * libretro/glsl-shaders.  This implementation keeps the characteristic
 * stages that matter for Falcon RGB/TV presentation: gamma-linearized cubic
 * reconstruction with anti-ringing, an adaptive beam profile, phosphor mask,
 * and output gamma/colour boost.  It runs at the output resolution and
 * samples the emulated raster in video pixels and lines: a raster that the
 * converter zoomed (nScreenZoomX/Y) is read one zoomed pixel per video pixel.
 * The caller says how the monitor shows a line (one or two scanlines, or
 * interlaced without gaps), and the beam profile is laid out on those
 * scanlines.  Overscan geometry is owned by videl.c and the status bar by
 * screen.c.
 *
 * Cost per frame:
 * - only the video lines whose pixels changed since the last call are
 *   reconstructed, and only the output rows they reach are drawn (a still
 *   picture, or a status bar update, costs a compare per line);
 * - a line is linearized once per video pixel, then reconstructed at every
 *   output column with fixed-point cubic weights; the beam table index (the
 *   brightest channel) is kept with it;
 * - the beam weights of every output row come from tables made with the
 *   geometry, one per row position between two scanlines (in 1/4096 of a
 *   scanline: coarser steps beat against the scanlines in a window that is
 *   not a whole number of rows per scanline);
 * - the output pass is integer: two multiply-adds a channel and a table that
 *   holds the mask, the colour boost and the output gamma.
 */
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "crt_hyllian.h"

#define HYLLIAN_INPUT_GAMMA         2.4f
#define HYLLIAN_OUTPUT_GAMMA        2.2f
#define HYLLIAN_BEAM_MIN_WIDTH      0.72f
#define HYLLIAN_BEAM_MAX_WIDTH      1.00f
#define HYLLIAN_SCANLINE_STRENGTH   0.58f
#define HYLLIAN_COLOR_BOOST         1.25f
#define HYLLIAN_MASK_INTENSITY      0.38f

/* Linear light in 14 bits; cubic weights in 14 bits; beam weights in 16. */
#define LIN_BITS        14
#define LIN_MAX         ((1 << LIN_BITS) - 1)
#define CUBIC_BITS      14
#define BEAM_BITS       16
#define BEAM_LEVELS     256             /* by the brightest channel */
#define BEAM_PHASES     4096            /* row positions between two scanlines */
#define OUT_LUT_SIZE    (2 << LIN_BITS) /* room for two beams' sum */

typedef struct {
	uint16_t c[3];  /* linear R, G, B */
	uint16_t beam;  /* beam table index: the brightest channel */
} lpix_t;

static uint16_t lin_lut[256];
/* Output gamma with the mask (lit / dimmed channel) and boost folded in. */
static uint8_t out_lit[OUT_LUT_SIZE], out_dim[OUT_LUT_SIZE];
static int out_luts_boost = -1;         /* the boost they were made for */
/* Beam weights by phase: [brightness], the line's weight at that distance;
 * made for the phases the rows use. */
static uint16_t *beam[BEAM_PHASES + 1];

/* Geometry, rebuilt when a dimension changes. */
static struct {
	int dst_width, dst_height;
	int src_width, src_height;
	int zoom_x, zoom_y;
	int scans_per_line;
	int columns, lines;
	int *taps;              /* 4 video columns per output column */
	int32_t *weights;       /* 4 cubic weights per output column */
	int *rows;              /* 2 video lines per output row */
	uint16_t *phase;        /* beam phase of the first line per output row */
	lpix_t *line_px;        /* reconstructed lines: lines x dst_width */
	uint16_t *lin;          /* one video line linearized: columns x 3 */
	uint32_t *seen;         /* the video pixels last reconstructed: lines x columns */
	uint8_t *dirty;         /* per line: changed in this call */
	bool valid;             /* line_px and the output match seen */
} geo;

static void init_luts(void)
{
	static bool ready;
	int i;

	if (ready)
		return;
	for (i = 0; i < 256; ++i)
		lin_lut[i] = (uint16_t)(powf(i / 255.0f, HYLLIAN_INPUT_GAMMA) * LIN_MAX + 0.5f);
	ready = true;
}

static void init_out_luts(bool boost)
{
	const float dim = 1.0f - HYLLIAN_MASK_INTENSITY;
	const float gain = boost ? HYLLIAN_COLOR_BOOST : 1.0f;
	int i;

	if (out_luts_boost == boost)
		return;
	for (i = 0; i < OUT_LUT_SIZE; ++i) {
		float v = (float)i / LIN_MAX * gain;
		float lit = v > 1.0f ? 1.0f : v;
		float dv = v * dim > 1.0f ? 1.0f : v * dim;

		out_lit[i] = (uint8_t)(powf(lit, 1.0f / HYLLIAN_OUTPUT_GAMMA) * 255.0f + 0.5f);
		out_dim[i] = (uint8_t)(powf(dv, 1.0f / HYLLIAN_OUTPUT_GAMMA) * 255.0f + 0.5f);
	}
	out_luts_boost = boost;
}

/* exp(-(4 * strength * d / width)^2) at the distance of phase p, the width
 * growing with the line's brightest channel. */
static bool beam_table(int p)
{
	const float pos = (float)p / BEAM_PHASES;
	int i;

	if (beam[p])
		return true;
	beam[p] = malloc(sizeof(uint16_t) * BEAM_LEVELS);
	if (!beam[p])
		return false;
	for (i = 0; i < BEAM_LEVELS; ++i) {
		const float bright = (float)i / (BEAM_LEVELS - 1);
		const float width = HYLLIAN_BEAM_MIN_WIDTH +
		                    (HYLLIAN_BEAM_MAX_WIDTH - HYLLIAN_BEAM_MIN_WIDTH) * bright;
		const float d = 4.0f * HYLLIAN_SCANLINE_STRENGTH * pos / width;

		beam[p][i] = (uint16_t)(expf(-d * d) * ((1 << BEAM_BITS) - 1) + 0.5f);
	}
	return true;
}

static int clampi(int value, int low, int high)
{
	return value < low ? low : value > high ? high : value;
}

static void free_geometry(void)
{
	free(geo.taps);
	free(geo.weights);
	free(geo.rows);
	free(geo.phase);
	free(geo.line_px);
	free(geo.lin);
	free(geo.seen);
	free(geo.dirty);
	memset(&geo, 0, sizeof(geo));
}

static bool update_geometry(int dst_width, int dst_height, int src_width,
                            int src_height, int zoom_x, int zoom_y,
                            int scans_per_line)
{
	const int repeat = scans_per_line > 0 ? scans_per_line : 1;
	int scans, x, y;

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

	geo.taps = malloc(sizeof(int) * 4 * dst_width);
	geo.weights = malloc(sizeof(int32_t) * 4 * dst_width);
	geo.rows = malloc(sizeof(int) * 2 * dst_height);
	geo.phase = malloc(sizeof(uint16_t) * dst_height);
	geo.line_px = malloc(sizeof(lpix_t) * (size_t)dst_width * geo.lines);
	geo.lin = malloc(sizeof(uint16_t) * 3 * geo.columns);
	geo.seen = malloc(sizeof(uint32_t) * (size_t)geo.columns * geo.lines);
	geo.dirty = malloc(geo.lines);
	if (!geo.taps || !geo.weights || !geo.rows || !geo.phase || !geo.line_px ||
	    !geo.lin || !geo.seen || !geo.dirty) {
		free_geometry();
		return false;
	}

	/* Output pixel centres mapped onto video pixel centres. */
	for (x = 0; x < dst_width; ++x) {
		float fx = ((float)x + 0.5f) * geo.columns / dst_width - 0.5f;
		const float fx_floor = floorf(fx);
		int ix = (int)fx_floor;
		float t = fx - ix, t2 = t * t, t3 = t2 * t;
		/* Catmull-Rom, Hyllian's default B=0/C=0.5 Mitchell-Netravali. */
		float w[4] = {
			-0.5f * t3 + t2 - 0.5f * t,
			1.5f * t3 - 2.5f * t2 + 1.0f,
			-1.5f * t3 + 2.0f * t2 + 0.5f * t,
			0.5f * t3 - 0.5f * t2
		};
		int k, sum = 0;

		for (k = 0; k < 4; ++k) {
			geo.taps[x * 4 + k] = clampi(ix - 1 + k, 0, geo.columns - 1);
			geo.weights[x * 4 + k] = (int32_t)lrintf(w[k] * (1 << CUBIC_BITS));
			sum += geo.weights[x * 4 + k];
		}
		geo.weights[x * 4 + 1] += (1 << CUBIC_BITS) - sum;	/* exactly 1 */
	}

	/* Each output row lies between two scanlines; the beam profile of
	 * both is evaluated at its distance from their centres, and each
	 * scanline shows the video line it repeats.  Interlaced lines have no
	 * gaps between them and are laid out one per line. */
	scans = geo.lines * repeat;
	for (y = 0; y < dst_height; ++y) {
		float fy = ((float)y + 0.5f) * scans / dst_height - 0.5f;
		const float fy_floor = floorf(fy);
		int iy = (int)fy_floor;

		geo.rows[y * 2] = clampi(iy, 0, scans - 1) / repeat;
		geo.rows[y * 2 + 1] = clampi(iy + 1, 0, scans - 1) / repeat;
		geo.phase[y] = (uint16_t)lrintf((fy - iy) * BEAM_PHASES);
		if (scans_per_line > 0 &&
		    (!beam_table(geo.phase[y]) || !beam_table(BEAM_PHASES - geo.phase[y]))) {
			free_geometry();
			return false;
		}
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

/* Linear-light cubic reconstruction of one video line at every output
 * column, clamped to the two central samples (anti-ringing). */
static void reconstruct_line(lpix_t *out, const uint32_t *seen)
{
	const int *taps = geo.taps;
	const int32_t *weights = geo.weights;
	uint16_t *lin = geo.lin;
	int x, c;

	for (x = 0; x < geo.columns; ++x) {
		const uint32_t p = seen[x];

		lin[x * 3 + 0] = lin_lut[(p >> 16) & 255];
		lin[x * 3 + 1] = lin_lut[(p >> 8) & 255];
		lin[x * 3 + 2] = lin_lut[p & 255];
	}

	for (x = 0; x < geo.dst_width; ++x, taps += 4, weights += 4, ++out) {
		const uint16_t *s0 = lin + taps[0] * 3, *s1 = lin + taps[1] * 3;
		const uint16_t *s2 = lin + taps[2] * 3, *s3 = lin + taps[3] * 3;
		int bright = 0;

		if (seen[taps[0]] == seen[taps[1]] && seen[taps[1]] == seen[taps[2]] &&
		    seen[taps[2]] == seen[taps[3]]) {
			/* flat: the cubic gives the pixel back */
			for (c = 0; c < 3; ++c) {
				out->c[c] = s1[c];
				if (s1[c] > bright)
					bright = s1[c];
			}
		} else {
			for (c = 0; c < 3; ++c) {
				const int lo = s1[c] < s2[c] ? s1[c] : s2[c];
				const int hi = s1[c] < s2[c] ? s2[c] : s1[c];
				int v = (s0[c] * weights[0] + s1[c] * weights[1] +
				         s2[c] * weights[2] + s3[c] * weights[3] +
				         (1 << (CUBIC_BITS - 1))) >> CUBIC_BITS;

				v = v < lo ? lo : v > hi ? hi : v;
				out->c[c] = (uint16_t)v;
				if (v > bright)
					bright = v;
			}
		}
		out->beam = (uint16_t)(bright >> (LIN_BITS - 8));
	}
}

/* Output pixels: linear values (LIN_BITS; two beams' sum stays below
 * OUT_LUT_SIZE: 2 * LIN_MAX * 65535 >> 16) through the grille's tables. */
static inline uint32_t pack_r(unsigned r, unsigned g, unsigned b)
{
	return (uint32_t)out_lit[r] << 16 | out_dim[g] << 8 | out_dim[b];
}

static inline uint32_t pack_g(unsigned r, unsigned g, unsigned b)
{
	return (uint32_t)out_dim[r] << 16 | out_lit[g] << 8 | out_dim[b];
}

static inline uint32_t pack_b(unsigned r, unsigned g, unsigned b)
{
	return (uint32_t)out_dim[r] << 16 | out_dim[g] << 8 | out_lit[b];
}

/* One output row from two reconstructed lines and their beam tables. */
static void beam_row(uint32_t *out, const lpix_t *p0, const lpix_t *p1,
                     const uint16_t *b0, const uint16_t *b1, int width)
{
	int x = 0;

#define BEAM_PIXEL(PACK) do { 		const uint32_t d0 = b0[p0->beam], d1 = b1[p1->beam]; 		out[x++] = PACK((p0->c[0] * d0 + p1->c[0] * d1) >> BEAM_BITS, 		                (p0->c[1] * d0 + p1->c[1] * d1) >> BEAM_BITS, 		                (p0->c[2] * d0 + p1->c[2] * d1) >> BEAM_BITS); 		++p0, ++p1; 	} while (0)

	for (; x + 3 <= width; ) {
		BEAM_PIXEL(pack_r);
		BEAM_PIXEL(pack_g);
		BEAM_PIXEL(pack_b);
	}
	if (x < width)
		BEAM_PIXEL(pack_r);
	if (x < width)
		BEAM_PIXEL(pack_g);
#undef BEAM_PIXEL
}

/* One output row of the nearest line (interlace: no gaps). */
static void flat_row(uint32_t *out, const lpix_t *p, int width)
{
	int x;

	for (x = 0; x < width; ++x, ++p) {
		const int dot = x % 3;

		out[x] = dot == 0 ? pack_r(p->c[0], p->c[1], p->c[2])
		       : dot == 1 ? pack_g(p->c[0], p->c[1], p->c[2])
		       : pack_b(p->c[0], p->c[1], p->c[2]);
	}
}

void CRT_Hyllian_Invalidate(void)
{
	geo.valid = false;
}

int CRT_Hyllian_Process(uint32_t *dst, int dst_width, int dst_height,
                        const uint32_t *src, int src_width, int src_height,
                        int src_pitch, int zoom_x, int zoom_y,
                        int scans_per_line, int *first_row, int *last_row)
{
	bool scanlines;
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
	scanlines = scans_per_line > 0;
	if (out_luts_boost != scanlines) {
		init_out_luts(scanlines);
		geo.valid = false;
	}

	/* The lines whose video pixels changed. */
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
		const int line0 = geo.rows[y * 2], line1 = geo.rows[y * 2 + 1];
		const lpix_t *p0 = geo.line_px + (size_t)line0 * dst_width;
		const lpix_t *p1 = geo.line_px + (size_t)line1 * dst_width;
		uint32_t *out = dst + (size_t)y * dst_width;

		if (geo.valid && !geo.dirty[line0] && !geo.dirty[line1])
			continue;
		if (first < 0)
			first = y;
		last = y;

		if (scanlines)
			beam_row(out, p0, p1, beam[geo.phase[y]],
			         beam[BEAM_PHASES - geo.phase[y]], dst_width);
		else
			flat_row(out, geo.phase[y] >= BEAM_PHASES / 2 ? p1 : p0, dst_width);
	}

	geo.valid = true;
	*first_row = first;
	*last_row = last;
	return first >= 0;
}
