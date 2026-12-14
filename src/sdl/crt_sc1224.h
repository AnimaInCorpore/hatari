/* The Atari SC1224's tube and video amplifier, for the CRT display shaders. */
#ifndef HATARI_CRT_SC1224_H
#define HATARI_CRT_SC1224_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#define SC1224_WEIGHT_BITS  14      /* horizontal kernel weights */
#define SC1224_MASK_BITS    12      /* mask transmission: 1 << 12 = all */
#define SC1224_MASK_X       48      /* mask phases over a row's R, G, B period */
#define SC1224_MASK_Y       32      /* mask phases over two dot rows */

/* A video line in linear light at the output columns; aux is the shader's. */
typedef struct {
	uint16_t c[3];
	uint16_t aux;
} sc1224_px_t;

typedef struct {
	int dst_width, dst_height;
	int columns;
	int ntaps;              /* video columns read per output column */
	int16_t *taps;          /* ntaps video columns per output column */
	int32_t *weights;       /* ntaps weights per output column, sum 1 << WEIGHT_BITS */
	uint8_t *mask_x;        /* mask phase per output column */
	uint8_t *mask_y;        /* mask phase per output row */
	uint16_t (*mask)[SC1224_MASK_X][4]; /* [y][x]: R, G, B transmission */
	bool uniform;           /* the output pixels show none of it: the mask is
	                         * mask_mean everywhere */
} sc1224_t;

/* The kernel and mask for dst_width x dst_height output pixels showing a
 * raster of columns x scans scanlines (interlaced: scans are half as far
 * apart), a video pixel lasting pixel_ns.  mask_mean is the average
 * transmission the shader's brightness was tuned for. */
bool SC1224_Init(sc1224_t *g, int dst_width, int dst_height, int columns,
                 int scans, bool interlaced, float pixel_ns, float mask_mean);
void SC1224_Free(sc1224_t *g);

/* One video line (lin: columns x 3, linear light; seen: its pixels) at
 * every output column. */
void SC1224_FilterLine(const sc1224_t *g, sc1224_px_t *out,
                       const uint16_t *lin, const uint32_t *seen);

/* Worker IDs index private line buffers. Both passes complete before
 * returning. Only the caller interacts with the SDL renderer. */
#define SC1224_THREADS 8
typedef void (*sc1224_job_t)(uint32_t *dst, int begin, int end, int id);
void SC1224_Run(sc1224_job_t job, uint32_t *dst, int begin, int end, size_t pixels);
void SC1224_Shutdown(void);

#endif
