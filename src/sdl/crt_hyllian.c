/*
 * Software crt-hyllian pass for Hatari's portable SDL renderer.
 *
 * The reference shader is Hyllian's CRT shader, distributed by
 * libretro/glsl-shaders.  This implementation keeps its gamma-linearized
 * processing, its adaptive beam profile and its output gamma/colour boost;
 * the horizontal softness and the phosphor mask are the Atari SC1224's
 * (crt_sc1224.c), laid out on the tube by the video's pixel clock.  It runs
 * at the output resolution and samples the emulated raster in video pixels
 * and lines: a raster that the converter zoomed (nScreenZoomX/Y) is read one
 * zoomed pixel per video pixel.  The caller says how the monitor shows a
 * line (one or two scanlines, or interlaced without gaps) and how long a
 * video pixel lasts.  Overscan geometry is owned by videl.c and the status
 * bar by screen.c.
 *
 * Cost per frame:
 * - only the video lines whose pixels changed since the last call are
 *   reconstructed, and only the output rows they reach are drawn (a still
 *   picture, or a status bar update, costs a compare per line);
 * - a line is linearized once per video pixel, then filtered at every
 *   output column with the monitor's fixed-point kernel; the beam table
 *   index (the brightest channel) is kept with it;
 * - the beam weights of every output row come from tables made with the
 *   geometry, one per row position between two scanlines (in 1/4096 of a
 *   scanline: coarser steps beat against the scanlines in a window that is
 *   not a whole number of rows per scanline);
 * - the output pass is integer: two multiply-adds a channel, the mask's
 *   transmission from a small table, and a table for the boost and gamma.
 */
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "crt_hyllian.h"
#include "crt_sc1224.h"

#define HYLLIAN_INPUT_GAMMA         2.4f
#define HYLLIAN_OUTPUT_GAMMA        2.2f
#define HYLLIAN_BEAM_MIN_WIDTH      0.72f
#define HYLLIAN_BEAM_MAX_WIDTH      1.00f
#define HYLLIAN_SCANLINE_STRENGTH   0.58f
#define HYLLIAN_COLOR_BOOST         1.25f
/* The average of the stripe mask the brightness was tuned with: one
 * channel lit, two at 1 - 0.38. */
#define HYLLIAN_MASK_MEAN           ((1.0f + 2.0f * (1.0f - 0.38f)) / 3.0f)

/* Linear light in 14 bits; beam weights in 16. */
#define LIN_BITS        14
#define LIN_MAX         ((1 << LIN_BITS) - 1)
#define BEAM_BITS       16
#define BEAM_LEVELS     256             /* by the brightest channel */
#define BEAM_PHASES     4096            /* row positions between two scanlines */
#define OUT_LUT_SIZE    (2 << LIN_BITS) /* room for two beams' sum */

static uint16_t lin_lut[256];
/* Output gamma with the boost folded in; out_flat also has the mask's
 * average, for a mask the output pixels cannot show. */
static uint8_t out_lut[OUT_LUT_SIZE], out_flat[OUT_LUT_SIZE];
static int out_lut_boost = -1;          /* the boost it was made for */
/* Beam weights by phase: [brightness], the line's weight at that distance;
 * made for the phases the rows use. */
static uint16_t *beam[BEAM_PHASES + 1];

/* Geometry, rebuilt when a dimension or the pixel clock changes. */
static struct {
	int dst_width, dst_height;
	int src_width, src_height;
	int zoom_x, zoom_y;
	int scans_per_line;
	float pixel_ns;
	int columns, lines;
	sc1224_t crt;           /* kernel and mask */
	int *rows;              /* 2 video lines per output row */
	uint16_t *phase;        /* beam phase of the first line per output row */
	sc1224_px_t *line_px;   /* reconstructed lines: lines x dst_width; aux = beam */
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

static void init_out_lut(bool boost)
{
	const float gain = boost ? HYLLIAN_COLOR_BOOST : 1.0f;
	int i;

	if (out_lut_boost == boost)
		return;
	for (i = 0; i < OUT_LUT_SIZE; ++i) {
		float v = (float)i / LIN_MAX * gain;
		float f = v * HYLLIAN_MASK_MEAN;

		v = v > 1.0f ? 1.0f : v;
		f = f > 1.0f ? 1.0f : f;
		out_lut[i] = (uint8_t)(powf(v, 1.0f / HYLLIAN_OUTPUT_GAMMA) * 255.0f + 0.5f);
		out_flat[i] = (uint8_t)(powf(f, 1.0f / HYLLIAN_OUTPUT_GAMMA) * 255.0f + 0.5f);
	}
	out_lut_boost = boost;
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
	SC1224_Free(&geo.crt);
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
                            int scans_per_line, float pixel_ns)
{
	const int repeat = scans_per_line > 0 ? scans_per_line : 1;
	int scans, y;

	if (geo.rows && geo.dst_width == dst_width && geo.dst_height == dst_height &&
	    geo.src_width == src_width && geo.src_height == src_height &&
	    geo.zoom_x == zoom_x && geo.zoom_y == zoom_y &&
	    geo.scans_per_line == scans_per_line && geo.pixel_ns == pixel_ns)
		return true;

	free_geometry();
	geo.columns = src_width / zoom_x;
	geo.lines = src_height / zoom_y;
	if (geo.columns < 1 || geo.lines < 1)
		return false;
	scans = geo.lines * repeat;

	geo.rows = malloc(sizeof(int) * 2 * dst_height);
	geo.phase = malloc(sizeof(uint16_t) * dst_height);
	geo.line_px = malloc(sizeof(sc1224_px_t) * (size_t)dst_width * geo.lines);
	geo.lin = malloc(sizeof(uint16_t) * 3 * geo.columns * SC1224_THREADS);
	geo.seen = calloc((size_t)geo.columns * geo.lines, sizeof(uint32_t));
	geo.dirty = malloc(geo.lines);
	if (!geo.rows || !geo.phase || !geo.line_px || !geo.lin || !geo.seen ||
	    !geo.dirty ||
	    !SC1224_Init(&geo.crt, dst_width, dst_height, geo.columns, scans,
	                 scans_per_line == 0, pixel_ns, HYLLIAN_MASK_MEAN)) {
		free_geometry();
		return false;
	}

	/* Each output row lies between two scanlines; the beam profile of
	 * both is evaluated at its distance from their centres, and each
	 * scanline shows the video line it repeats.  Interlaced lines have no
	 * gaps between them and are laid out one per line. */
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
	geo.pixel_ns = pixel_ns;
	geo.valid = false;
	return true;
}

/* One video line in linear light through the monitor at every output
 * column, with its beam table index. */
static void reconstruct_line(sc1224_px_t *out, const uint32_t *seen, uint16_t *lin)
{
	int x;

	for (x = 0; x < geo.columns; ++x) {
		const uint32_t p = seen[x];

		lin[x * 3 + 0] = lin_lut[(p >> 16) & 255];
		lin[x * 3 + 1] = lin_lut[(p >> 8) & 255];
		lin[x * 3 + 2] = lin_lut[p & 255];
	}
	SC1224_FilterLine(&geo.crt, out, lin, seen);
	for (x = 0; x < geo.dst_width; ++x, ++out) {
		int bright = out->c[0] > out->c[1] ? out->c[0] : out->c[1];

		bright = out->c[2] > bright ? out->c[2] : bright;
		out->aux = (uint16_t)(bright >> (LIN_BITS - 8));
	}
}

/* A pixel from linear values (two beams' sum stays below OUT_LUT_SIZE:
 * 2 * LIN_MAX * 65535 >> 16) through the mask and the output table. */
static inline uint32_t pack(uint32_t r, uint32_t g, uint32_t b, const uint16_t *m)
{
	return (uint32_t)out_lut[(r * m[0]) >> SC1224_MASK_BITS] << 16 |
	       (uint32_t)out_lut[(g * m[1]) >> SC1224_MASK_BITS] << 8 |
	       out_lut[(b * m[2]) >> SC1224_MASK_BITS];
}

/* One output row from two reconstructed lines and their beam tables. */
static void beam_row(uint32_t *out, const sc1224_px_t *p0, const sc1224_px_t *p1,
                     const uint16_t *b0, const uint16_t *b1,
                     const uint16_t (*mask)[4], int width)
{
	const uint8_t *mask_x = geo.crt.mask_x;
	int x;

	if (geo.crt.uniform) {
		for (x = 0; x < width; ++x, ++p0, ++p1) {
			const uint32_t d0 = b0[p0->aux], d1 = b1[p1->aux];

			out[x] = (uint32_t)out_flat[(p0->c[0] * d0 + p1->c[0] * d1) >> BEAM_BITS] << 16 |
			         (uint32_t)out_flat[(p0->c[1] * d0 + p1->c[1] * d1) >> BEAM_BITS] << 8 |
			         out_flat[(p0->c[2] * d0 + p1->c[2] * d1) >> BEAM_BITS];
		}
		return;
	}
	for (x = 0; x < width; ++x, ++p0, ++p1) {
		const uint32_t d0 = b0[p0->aux], d1 = b1[p1->aux];

		out[x] = pack((p0->c[0] * d0 + p1->c[0] * d1) >> BEAM_BITS,
		              (p0->c[1] * d0 + p1->c[1] * d1) >> BEAM_BITS,
		              (p0->c[2] * d0 + p1->c[2] * d1) >> BEAM_BITS,
		              mask[mask_x[x]]);
	}
}

/* One output row of the nearest line (interlace: no gaps). */
static void flat_row(uint32_t *out, const sc1224_px_t *p,
                     const uint16_t (*mask)[4], int width)
{
	const uint8_t *mask_x = geo.crt.mask_x;
	int x;

	for (x = 0; x < width; ++x, ++p)
		out[x] = pack(p->c[0], p->c[1], p->c[2], mask[mask_x[x]]);
}

void CRT_Hyllian_Invalidate(void)
{
	geo.valid = false;
}

static void reconstruct(uint32_t *unused, int begin, int end, int id)
{
	uint16_t *lin = geo.lin + (size_t)id * 3 * geo.columns;

	for (int line = begin; line < end; ++line) {
		if (geo.dirty[line])
			reconstruct_line(geo.line_px + (size_t)line * geo.dst_width,
			                 geo.seen + (size_t)line * geo.columns, lin);
	}
}

static void shade(uint32_t *dst, int begin, int end, int id)
{
	const int dst_width = geo.dst_width;
	int y;
	const bool scanlines = geo.scans_per_line > 0;

	for (y = begin; y < end; ++y) {
		const int line0 = geo.rows[y * 2], line1 = geo.rows[y * 2 + 1];
		const sc1224_px_t *p0 = geo.line_px + (size_t)line0 * dst_width;
		const sc1224_px_t *p1 = geo.line_px + (size_t)line1 * dst_width;
		const uint16_t (*mask)[4] = geo.crt.mask[geo.crt.mask_y[y]];
		uint32_t *out = dst + (size_t)y * dst_width;

		if (!geo.dirty[line0] && !geo.dirty[line1])
			continue;

		if (scanlines)
			beam_row(out, p0, p1, beam[geo.phase[y]],
			         beam[BEAM_PHASES - geo.phase[y]], mask, dst_width);
		else
			flat_row(out, geo.phase[y] >= BEAM_PHASES / 2 ? p1 : p0,
			         mask, dst_width);
	}
}

int CRT_Hyllian_Process(uint32_t *dst, int dst_width, int dst_height,
                        const uint32_t *src, int src_width, int src_height,
                        int src_pitch, int zoom_x, int zoom_y,
                        int scans_per_line, float pixel_ns,
                        int *first_row, int *last_row)
{
	bool scanlines;
	int x, y, line, first = -1, last = -1;
	int changed_lines = 0, changed_rows = 0;

	*first_row = *last_row = -1;
	if (dst_width < 1 || dst_height < 1)
		return 0;
	if (zoom_x < 1)
		zoom_x = 1;
	if (zoom_y < 1)
		zoom_y = 1;

	init_luts();
	if (!update_geometry(dst_width, dst_height, src_width, src_height,
	                     zoom_x, zoom_y, scans_per_line, pixel_ns))
		return 0;
	scanlines = scans_per_line > 0;
	if (out_lut_boost != scanlines) {
		init_out_lut(scanlines);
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
			++changed_lines;
	}

	if (!changed_lines)
		return 0;
	SC1224_Run(reconstruct, NULL, 0, geo.lines, (size_t)changed_lines * dst_width);
	for (y = 0; y < dst_height; ++y) {
		if (geo.dirty[geo.rows[2 * y]] || geo.dirty[geo.rows[2 * y + 1]]) {
			if (first < 0)
				first = y;
			last = y;
			++changed_rows;
		}
	}
	if (changed_rows)
		SC1224_Run(shade, dst, first, last + 1, (size_t)changed_rows * dst_width);

	geo.valid = true;
	*first_row = first;
	*last_row = last;
	return first >= 0;
}
