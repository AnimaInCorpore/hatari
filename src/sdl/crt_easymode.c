/*
 * Software port of crt-easymode for Hatari's portable SDL renderer.
 *
 * The reference shader is CRT Shader by EasyMode, distributed under the GPL
 * in libretro/slang-shaders.  This implementation keeps its input
 * gamma/dilation, adaptive scanline beam, output gamma and brightness boost;
 * the horizontal softness and the phosphor mask are the Atari SC1224's
 * (crt_sc1224.c), laid out on the tube by the video's pixel clock.
 *
 * Like the Hyllian pass it runs at the output resolution: the scanlines are
 * gaps between the video lines.  The emulated raster is read in video pixels
 * and lines (a raster the converter zoomed with nScreenZoomX/Y is read one
 * zoomed pixel per video pixel), and the caller says how the monitor shows a
 * line (one or two scanlines, or interlaced without gaps) and how long a
 * video pixel lasts.  The status bar is drawn by screen.c.
 *
 * As in crt_hyllian.c, only changed video lines are reconstructed and only
 * the output rows they reach are drawn; the arithmetic is fixed point, the
 * scanline weight of a row is averaged over its height, the mask comes from
 * a small table and the output table holds gamma and boost.
 */
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "crt_easymode.h"
#include "crt_sc1224.h"

#define EASYMODE_GAMMA_INPUT        2.0f
#define EASYMODE_GAMMA_OUTPUT       1.8f
#define EASYMODE_DILATION           1.0f
/* The average of the stripe mask the brightness was tuned with: one
 * channel lit, two at 1 - 0.30. */
#define EASYMODE_MASK_MEAN          ((1.0f + 2.0f * (1.0f - 0.30f)) / 3.0f)
#define EASYMODE_SCANLINE_STRENGTH  1.0f
#define EASYMODE_BEAM_WIDTH         1.5f
#define EASYMODE_BRIGHT_MIN         0.35f
#define EASYMODE_BRIGHT_MAX         0.65f
#define EASYMODE_BRIGHT_BOOST       1.2f

#define LIN_BITS        14
#define LIN_MAX         ((1 << LIN_BITS) - 1)
#define SCALE_BITS      16
#define ROW_SAMPLES     16

static uint16_t input_lut[256];
/* out_flat also has the mask's average, for a mask the output pixels
 * cannot show. */
static uint8_t out_lut[LIN_MAX + 1], out_flat[LIN_MAX + 1];

/* Geometry, rebuilt when a dimension changes. */
static struct {
	int dst_width, dst_height;
	int src_width, src_height;
	int zoom_x, zoom_y;
	int scans_per_line;
	float pixel_ns;
	int columns, lines;
	sc1224_t crt;       /* kernel and mask */
	int *rows;          /* video line per output row */
	uint32_t *weight;   /* scanline weight per output row, SCALE_BITS */
	sc1224_px_t *line_px; /* reconstructed lines: lines x dst_width; aux: how
	                       * much of the gap a pixel fills, 0..256 */
	uint16_t *lin;      /* one video line linearized: columns x 3 */
	uint32_t *seen;     /* the video pixels last reconstructed: lines x columns */
	uint8_t *dirty;     /* per line: changed in this call */
	bool valid;
} geo;

static void init_luts(void)
{
	static bool ready;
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
	/* Output transfer and the brightness boost. */
	for (i = 0; i <= LIN_MAX; ++i) {
		const float v = (float)i / LIN_MAX;
		const float out = powf(v, 1.0f / EASYMODE_GAMMA_OUTPUT) * EASYMODE_BRIGHT_BOOST;
		const float flat = powf(v * EASYMODE_MASK_MEAN, 1.0f / EASYMODE_GAMMA_OUTPUT) *
		                   EASYMODE_BRIGHT_BOOST;

		out_lut[i] = (uint8_t)((out > 1.0f ? 1.0f : out) * 255.0f + 0.5f);
		out_flat[i] = (uint8_t)((flat > 1.0f ? 1.0f : flat) * 255.0f + 0.5f);
	}
	ready = true;
}

static int clampi(int value, int low, int high)
{
	return value < low ? low : value > high ? high : value;
}

static void free_geometry(void)
{
	SC1224_Free(&geo.crt);
	free(geo.rows);
	free(geo.weight);
	free(geo.line_px);
	free(geo.lin);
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
                            int scans_per_line, float pixel_ns)
{
	const int repeat = scans_per_line > 0 ? scans_per_line : 1;
	int scans, y, s;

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
	geo.rows = malloc(sizeof(int) * dst_height);
	geo.weight = malloc(sizeof(uint32_t) * dst_height);
	geo.line_px = malloc(sizeof(sc1224_px_t) * (size_t)dst_width * geo.lines);
	geo.lin = malloc(sizeof(uint16_t) * 3 * geo.columns * SC1224_THREADS);
	geo.seen = calloc((size_t)geo.columns * geo.lines, sizeof(uint32_t));
	geo.dirty = malloc(geo.lines);
	if (!geo.rows || !geo.weight || !geo.line_px || !geo.lin || !geo.seen ||
	    !geo.dirty ||
	    !SC1224_Init(&geo.crt, dst_width, dst_height, geo.columns, scans,
	                 scans_per_line == 0, pixel_ns, EASYMODE_MASK_MEAN)) {
		free_geometry();
		return false;
	}

	/* The scanline weight averaged over each output row (no beat between
	 * the rows and the scanlines); interlaced lines leave no gaps. */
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
	geo.pixel_ns = pixel_ns;
	geo.valid = false;
	return true;
}

/* One video line in linear light through the monitor at every output
 * column, with how much of the scanline gap each pixel fills. */
static void reconstruct_line(sc1224_px_t *out, const uint32_t *seen, uint16_t *lin)
{
	const int lo = (int)lrintf(EASYMODE_BRIGHT_MIN * 256.0f);
	const int hi = (int)lrintf(EASYMODE_BRIGHT_MAX * 256.0f);
	int x;

	for (x = 0; x < geo.columns; ++x) {
		const uint32_t p = seen[x];

		lin[x * 3 + 0] = input_lut[(p >> 16) & 255];
		lin[x * 3 + 1] = input_lut[(p >> 8) & 255];
		lin[x * 3 + 2] = input_lut[p & 255];
	}
	SC1224_FilterLine(&geo.crt, out, lin, seen);
	for (x = 0; x < geo.dst_width; ++x, ++out) {
		int max = out->c[0] > out->c[1] ? out->c[0] : out->c[1];
		int luma, bright;

		max = out->c[2] > max ? out->c[2] : max;
		/* Bright pixels fill more of the gap: the mean of the brightest
		 * channel and the luma, clamped, in 1/256. */
		luma = (out->c[0] * 13933 + out->c[1] * 46871 + out->c[2] * 4732) >> 16;
		bright = ((max + luma) * 128) >> LIN_BITS;
		out->aux = (uint16_t)clampi(bright, lo, hi);
	}
}

/* A pixel from linear values (at most LIN_MAX) through the mask and the
 * output table. */
static inline uint32_t pack(uint32_t r, uint32_t g, uint32_t b, const uint16_t *m)
{
	return (uint32_t)out_lut[(r * m[0]) >> SC1224_MASK_BITS] << 16 |
	       (uint32_t)out_lut[(g * m[1]) >> SC1224_MASK_BITS] << 8 |
	       out_lut[(b * m[2]) >> SC1224_MASK_BITS];
}

/* One output row: each pixel scaled by the row's scanline weight, filled
 * towards full by its brightness (the pixel's scale never exceeds 1). */
static void scan_row(uint32_t *out, const sc1224_px_t *p, uint32_t weight,
                     const uint16_t (*mask)[4], int width)
{
	const uint32_t gap = (1u << SCALE_BITS) - weight;
	const uint8_t *mask_x = geo.crt.mask_x;
	int x;

	if (gap == 0) {
		for (x = 0; x < width; ++x, ++p)
			out[x] = pack(p->c[0], p->c[1], p->c[2], mask[mask_x[x]]);
		return;
	}
	if (geo.crt.uniform) {
		for (x = 0; x < width; ++x, ++p) {
			const uint32_t scale = weight + ((p->aux * gap) >> 8);

			out[x] = (uint32_t)out_flat[(p->c[0] * scale) >> SCALE_BITS] << 16 |
			         (uint32_t)out_flat[(p->c[1] * scale) >> SCALE_BITS] << 8 |
			         out_flat[(p->c[2] * scale) >> SCALE_BITS];
		}
		return;
	}
	for (x = 0; x < width; ++x, ++p) {
		const uint32_t scale = weight + ((p->aux * gap) >> 8);

		out[x] = pack((p->c[0] * scale) >> SCALE_BITS,
		              (p->c[1] * scale) >> SCALE_BITS,
		              (p->c[2] * scale) >> SCALE_BITS, mask[mask_x[x]]);
	}
}

void CRT_EasyMode_Invalidate(void)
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

	for (y = begin; y < end; ++y) {
		const sc1224_px_t *p = geo.line_px + (size_t)geo.rows[y] * dst_width;
		const uint32_t weight = geo.weight[y];
		uint32_t *out = dst + (size_t)y * dst_width;

		if (!geo.dirty[geo.rows[y]])
			continue;

		scan_row(out, p, weight, geo.crt.mask[geo.crt.mask_y[y]], dst_width);
	}
}

int CRT_EasyMode_Process(uint32_t *dst, int dst_width, int dst_height,
                         const uint32_t *src, int src_width, int src_height,
                         int src_pitch, int zoom_x, int zoom_y,
                         int scans_per_line, float pixel_ns,
                         int *first_row, int *last_row)
{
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
		if (geo.dirty[geo.rows[y]]) {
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
