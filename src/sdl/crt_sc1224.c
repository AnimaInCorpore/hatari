/*
 * The Atari SC1224 colour monitor for the CRT display shaders: how sharp a
 * video pixel is drawn, and its shadow mask, both laid out on the tube in
 * millimetres and so tied to the video's pixel clock and line rate.
 *
 * Atari's "SC1224 VERSION 2 Color Monitor Specifications" (manual, 1985):
 * 12-inch, 90 degree tube with in-line guns, dot trio phosphor at 0.385 mm
 * pitch; 640 x 200 dots on a 216 x 160 mm display; video bandwidth 16 MHz
 * (-3 dB); 15.75 kHz.
 *
 * - The beam crosses 216 mm in the ST's 640 high-resolution pixels at
 *   16.02 MHz: 5.41 mm a microsecond.  A video pixel of pixel_ns is that
 *   wide, whatever mode it comes from: 0.67 mm at 8 MHz, 0.17 mm at 32 MHz.
 *   Scanlines are 0.8 mm apart (200 in 160 mm).
 * - Horizontal softness: each video pixel is a step of the signal, smoothed
 *   by the video amplifier (a Gaussian falling 3 dB at 16 MHz, sigma 8.3 ns)
 *   and by the beam spot (a Gaussian, sigma 0.21 mm = 39 ns: the spot size
 *   is not specified; this is the Hyllian beam's at mid brightness on 0.8 mm
 *   scanlines).  So a 32 MHz pixel is blurred over about three of its
 *   neighbours and an 8 MHz one keeps a sharp edge.  Both blurs are applied
 *   in linear light (the amplifier's, strictly, acts on the signal before
 *   the tube's gamma).
 * - The mask: a delta of phosphor dots, R, G, B along rows 0.222 mm apart
 *   (0.385 / sqrt 3), rows 0.19 mm apart, every other row shifted by one and
 *   a half dots (each colour's dots then lie 0.385 mm from their nearest).
 *   The dots are taken as discs 0.6 dots wide (not specified).  The pattern
 *   is drawn from its Fourier series, each component weighted by how well the
 *   output pixels can show it (a pixel-sized box, and nothing above 0.4
 *   cycles a pixel): no moire, and a mask finer than the output pixels shows
 *   as its average.  At 8 MHz in a 1536-pixel-wide window an output pixel is
 *   0.17 mm of the tube, too coarse for the dots; at about 2.5 times that
 *   the dots show.
 * - Contrast: the shader's brightness was tuned for an average transmission
 *   (mask_mean).  The pattern as shown, scaled to that average, keeps its
 *   contrast while its brightest point stays within the display's range;
 *   beyond that (a dot several times brighter than the average, which no
 *   display shows) its brightest point is 1 and its darkest is lifted to
 *   keep the average.
 */
#include "config.h"
#if ENABLE_SDL3 && !defined(__EMSCRIPTEN__)
#include <SDL3/SDL.h>
#endif
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "crt_sc1224.h"

#define DOT_PITCH_MM        0.385f      /* nearest dots of one colour */
#define DISPLAY_WIDTH_MM    216.0f      /* 640 dots */
#define DISPLAY_HEIGHT_MM   160.0f      /* 200 lines */
#define ST_HIRES_HZ         16021200.0f /* those 640: 32.0424 MHz / 2 */
#define BANDWIDTH_HZ        16.0e6f     /* -3 dB */
/* Not specified: */
#define SPOT_SIGMA_MM       0.21f
#define DOT_DIAMETER        0.6f        /* of the distance between dots */

#define SCAN_MM_PER_NS      (DISPLAY_WIDTH_MM / (640.0f * 1.0e9f / ST_HIRES_HZ))
#define LINE_MM             (DISPLAY_HEIGHT_MM / 200.0f)
#define MAX_TAPS            16
#define PI                  3.14159265f

static int ifloor(float v)
{
	const float f = floorf(v);

	return (int)f;
}

void SC1224_Free(sc1224_t *g)
{
	free(g->taps);
	free(g->weights);
	free(g->mask_x);
	free(g->mask_y);
	free(g->mask);
	memset(g, 0, sizeof(*g));
}

/* The video pixels a step each, through both Gaussians and averaged over
 * the output pixel: one Gaussian of their combined width (the box of the
 * output pixel by its variance), integrated over each video pixel. */
static bool init_kernel(sc1224_t *g, float pixel_ns)
{
	/* exp(-2 pi^2 sigma^2 f^2) = 1 / sqrt 2 at the bandwidth */
	const float amp_ns = sqrtf(logf(2.0f)) / (2.0f * PI * BANDWIDTH_HZ) * 1.0e9f;
	const float spot_ns = SPOT_SIGMA_MM / SCAN_MM_PER_NS;
	const float step = (float)g->columns / g->dst_width;
	const float sigma_px = sqrtf(amp_ns * amp_ns + spot_ns * spot_ns) / pixel_ns;
	const float s = sqrtf(sigma_px * sigma_px + step * step / 12.0f);
	int n = ifloor(7.0f * s) + 2;
	int x, k;

	if (n > MAX_TAPS)
		n = MAX_TAPS;
	g->ntaps = n;
	g->taps = malloc(sizeof(int16_t) * n * g->dst_width);
	g->weights = malloc(sizeof(int32_t) * n * g->dst_width);
	if (!g->taps || !g->weights)
		return false;

	for (x = 0; x < g->dst_width; ++x) {
		const float u = ((float)x + 0.5f) * step;
		const int k0 = ifloor(u - 0.5f * n + 0.5f);
		int16_t *taps = g->taps + x * n;
		int32_t *weights = g->weights + x * n;
		int sum = 0, big = 0;

		for (k = 0; k < n; ++k) {
			const int col = k0 + k;
			const float a = ((float)col - u) / (s * sqrtf(2.0f));
			const float b = ((float)col + 1.0f - u) / (s * sqrtf(2.0f));

			taps[k] = (int16_t)(col < 0 ? 0 : col >= g->columns ? g->columns - 1 : col);
			weights[k] = (int32_t)lrintf(0.5f * (erff(b) - erff(a)) *
			                             (1 << SC1224_WEIGHT_BITS));
			sum += weights[k];
			if (weights[k] > weights[big])
				big = k;
		}
		weights[big] += (1 << SC1224_WEIGHT_BITS) - sum;	/* exactly 1 */
	}
	return true;
}

/* How much of a component the output pixels show: a pixel-sized box, then
 * nothing from 0.4 cycles a pixel on (falling from 0.25). */
static float shown(float fx, float fy)
{
	const float f = sqrtf(fx * fx + fy * fy);
	float box = 1.0f, taper;

	if (f >= 0.4f)
		return 0.0f;
	taper = f <= 0.25f ? 1.0f : 0.5f + 0.5f * cosf(PI * (f - 0.25f) / 0.15f);
	if (fx != 0.0f)
		box *= sinf(PI * fx) / (PI * fx);
	if (fy != 0.0f)
		box *= sinf(PI * fy) / (PI * fy);
	return box * taper;
}

static bool init_mask(sc1224_t *g, int scans, bool interlaced, float pixel_ns,
                      float mean)
{
	const float dot = DOT_PITCH_MM / sqrtf(3.0f);     /* between dots */
	const float period_x = 3.0f * dot;                 /* R, G, B along a row */
	const float period_y = DOT_PITCH_MM;               /* two rows */
	const float sigma = DOT_DIAMETER * dot / 4.0f;     /* a disc's, per axis */
	const float mm_x = g->columns * pixel_ns * SCAN_MM_PER_NS / g->dst_width;
	const float mm_y = scans * (interlaced ? LINE_MM / 2.0f : LINE_MM) / g->dst_height;
	const int max_h = (int)(0.4f * period_x / mm_x) + 1;
	const int max_k = (int)(0.4f * period_y / mm_y) + 1;
	static float shape[SC1224_MASK_Y][SC1224_MASK_X][3];
	float most = 0.0f, strength;
	int h, k, x, y, c;

	g->mask_x = malloc(g->dst_width);
	g->mask_y = malloc(g->dst_height);
	g->mask = malloc(sizeof(*g->mask) * SC1224_MASK_Y);
	if (!g->mask_x || !g->mask_y || !g->mask)
		return false;

	for (y = 0; y < SC1224_MASK_Y; ++y)
		for (x = 0; x < SC1224_MASK_X; ++x)
			for (c = 0; c < 3; ++c) {
				/* colour c's dots lie c dots right of red's */
				const float px = (float)x / SC1224_MASK_X - c / 3.0f;
				const float py = (float)y / SC1224_MASK_Y;
				float m = 1.0f;

				/* half the plane of components (h, k) with h + k even */
				for (k = 0; k <= max_k; ++k)
					for (h = -max_h; h <= max_h; ++h) {
						const float fx = h / period_x, fy = k / period_y;
						float a;

						if (((h + k) & 1) || (k == 0 && h <= 0))
							continue;
						a = shown(fx * mm_x, fy * mm_y);
						if (a == 0.0f)
							continue;
						a *= expf(-2.0f * PI * PI * sigma * sigma * (fx * fx + fy * fy));
						m += 2.0f * a * cosf(2.0f * PI * (h * px + k * py));
					}
				shape[y][x][c] = m > 0.0f ? m : 0.0f;
				most = shape[y][x][c] > most ? shape[y][x][c] : most;
			}

	/* The pattern (its average 1) as transmission, its average mean. */
	strength = most * mean <= 1.0f ? -1.0f : (1.0f - mean) / (1.0f - 1.0f / most);
	for (y = 0; y < SC1224_MASK_Y; ++y)
		for (x = 0; x < SC1224_MASK_X; ++x)
			for (c = 0; c < 3; ++c) {
				const float m = shape[y][x][c];
				float t = strength < 0.0f ? m * mean
				                          : 1.0f - strength * (1.0f - m / most);

				t = t > 1.0f ? 1.0f : t;
				g->mask[y][x][c] = (uint16_t)lrintf(t * (1 << SC1224_MASK_BITS));
			}

	/* No component shown: the mask is its average everywhere. */
	g->uniform = true;
	for (y = 0; y < SC1224_MASK_Y; ++y)
		for (x = 0; x < SC1224_MASK_X; ++x)
			for (c = 0; c < 3; ++c)
				if (g->mask[y][x][c] != g->mask[0][0][0])
					g->uniform = false;

	for (x = 0; x < g->dst_width; ++x)
		g->mask_x[x] = (uint8_t)(ifloor(((float)x + 0.5f) * mm_x / period_x *
		                                     SC1224_MASK_X + 0.5f) % SC1224_MASK_X);
	for (y = 0; y < g->dst_height; ++y)
		g->mask_y[y] = (uint8_t)(ifloor(((float)y + 0.5f) * mm_y / period_y *
		                                     SC1224_MASK_Y + 0.5f) % SC1224_MASK_Y);
	return true;
}

bool SC1224_Init(sc1224_t *g, int dst_width, int dst_height, int columns,
                 int scans, bool interlaced, float pixel_ns, float mask_mean)
{
	SC1224_Free(g);
	if (dst_width < 1 || dst_height < 1 || columns < 1 || scans < 1 ||
	    !(pixel_ns > 0.0f))
		return false;
	g->dst_width = dst_width;
	g->dst_height = dst_height;
	g->columns = columns;
	if (!init_kernel(g, pixel_ns) ||
	    !init_mask(g, scans, interlaced, pixel_ns, mask_mean)) {
		SC1224_Free(g);
		return false;
	}
	return true;
}

void SC1224_FilterLine(const sc1224_t *g, sc1224_px_t *out,
                       const uint16_t *lin, const uint32_t *seen)
{
	const int n = g->ntaps;
	const int16_t *taps = g->taps;
	const int32_t *weights = g->weights;
	int x, k;

	for (x = 0; x < g->dst_width; ++x, taps += n, weights += n, ++out) {
		const uint32_t first = seen[taps[0]];
		uint32_t r = 0, gr = 0, b = 0;

		for (k = 1; k < n && seen[taps[k]] == first; ++k)
			;
		if (k == n) {
			/* flat: the pixel itself */
			const uint16_t *s = lin + taps[0] * 3;

			out->c[0] = s[0];
			out->c[1] = s[1];
			out->c[2] = s[2];
			continue;
		}
		for (k = 0; k < n; ++k) {
			const uint16_t *s = lin + taps[k] * 3;
			const uint32_t w = (uint32_t)weights[k];

			r += s[0] * w;
			gr += s[1] * w;
			b += s[2] * w;
		}
		out->c[0] = (uint16_t)((r + (1u << (SC1224_WEIGHT_BITS - 1))) >> SC1224_WEIGHT_BITS);
		out->c[1] = (uint16_t)((gr + (1u << (SC1224_WEIGHT_BITS - 1))) >> SC1224_WEIGHT_BITS);
		out->c[2] = (uint16_t)((b + (1u << (SC1224_WEIGHT_BITS - 1))) >> SC1224_WEIGHT_BITS);
	}
}

/* Large outputs are CPU-bound. Give each worker a disjoint band. Only
 * the caller touches the SDL texture. Sleep between passes so emulation
 * never competes with spinning workers. SDL2 and web builds stay serial. */
#if ENABLE_SDL3 && !defined(__EMSCRIPTEN__)
typedef struct {
	SDL_Thread *thread;
	SDL_Semaphore *start, *done;
	sc1224_job_t job;
	uint32_t *dst;
	int first, end;
} Worker;

static Worker workers[SC1224_THREADS-1];
static int count;

static int SDLCALL worker_main(void *arg)
{
	Worker *w = arg;
	for (;;) {
		SDL_WaitSemaphore(w->start);
		if (!w->job)
			return 0;
		w->job(w->dst, w->first, w->end, (int)(w - workers) + 1);
		SDL_SignalSemaphore(w->done);
	}
}

static bool start_worker(Worker *w)
{
	w->start = SDL_CreateSemaphore(0);
	w->done = SDL_CreateSemaphore(0);
	if (w->start && w->done)
		w->thread = SDL_CreateThread(worker_main, "CRT", w);
	if (w->thread)
		return true;
	if (w->start) SDL_DestroySemaphore(w->start);
	if (w->done) SDL_DestroySemaphore(w->done);
	return false;
}
#endif

void SC1224_Run(sc1224_job_t job, uint32_t *dst, int begin, int end, size_t pixels)
{
#if ENABLE_SDL3 && !defined(__EMSCRIPTEN__)
	int rows = end - begin;
	int n = (int)(pixels / 100000);
	if (n > 0) {
		int cpus = SDL_GetNumLogicalCPUCores();
		if (cpus < 1) cpus = 1;
		if (n > cpus - 1) n = cpus - 1;
		if (n >= SC1224_THREADS) n = SC1224_THREADS - 1;
		while (count < n && start_worker(&workers[count]))
			++count;
		if (n > count) n = count;
		for (int i = 0; i < n; ++i) {
			Worker *w = &workers[i];
			w->job = job;
			w->dst = dst;
			w->first = begin + rows * (i+1) / (n+1);
			w->end = begin + rows * (i+2) / (n+1);
			SDL_SignalSemaphore(w->start);
		}
		job(dst, begin, begin + rows / (n+1), 0);
		for (int i = 0; i < n; ++i)
			SDL_WaitSemaphore(workers[i].done);
		return;
	}
#endif
	job(dst, begin, end, 0);
}

void SC1224_Shutdown(void)
{
#if ENABLE_SDL3 && !defined(__EMSCRIPTEN__)
	while (count) {
		Worker *w = &workers[--count];
		w->job = NULL;
		SDL_SignalSemaphore(w->start);
		SDL_WaitThread(w->thread, NULL);
		SDL_DestroySemaphore(w->start);
		SDL_DestroySemaphore(w->done);
		w->thread = NULL;
	}
#endif
}
