/* SDL3 software CRT regression and timing test. Times exclude upload. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <SDL3/SDL.h>
#include "crt_hyllian.h"
#include "crt_easymode.h"
#ifndef BASELINE
#include "crt_sc1224.h"
#endif

#define W 384
#define H 288
#define PITCH (W * 2 + 11)
static uint32_t src[2 * H][PITCH];

static void test(int w, int h, int mode, int scans)
{
	size_t bytes = (size_t)w * h * 4;
	uint32_t *dst = malloc(bytes), *ref = malloc(bytes);
	int n = w > 2000 ? 10 : 24;
	int x, y, i, change, first, last;
	if (!dst || !ref)
		abort();
	for (y = 0; y < H; ++y)
		for (x = 0; x < W; ++x)
			src[y*2][x*2] = ((x * 1329181u) ^ (y * 128711u)) & 0xffffff;
#define DRAW(p) (mode ? CRT_EasyMode_Process : CRT_Hyllian_Process)(p,w,h,src[0],W*2,H*2,sizeof(src[0]),2,2,scans,125.0f,&first,&last)
	(mode ? CRT_EasyMode_Invalidate : CRT_Hyllian_Invalidate)();
	if (!DRAW(dst) || first != 0 || last != h - 1)
		abort();
	printf("%s %dx%d scans=%d", mode ? "easy" : "hyllian", w, h, scans);
	for (change = 0; change < 3; ++change) {
		Uint64 start = SDL_GetPerformanceCounter();
		for (i = 0; i < n; ++i) {
			if (change == 0) {
				for (y = 0; y < H; ++y)
					src[y*2][2*((y + i) % W)] ^= 0x7fffff;
			} else if (change == 1) {
				src[i*2][0] ^= 0xabcdef;
			}
			DRAW(dst);
		}
		printf(" %.3f", 1000. * (SDL_GetPerformanceCounter() - start) / SDL_GetPerformanceFrequency() / n);
	}
	puts("");
	if (DRAW(dst) || first != -1 || last != -1)
		abort();
	src[2*H-2][2*W-2] ^= 0xffffff;
	DRAW(dst);
	(mode ? CRT_EasyMode_Invalidate : CRT_Hyllian_Invalidate)();
	memset(ref, 0x55, bytes);
	DRAW(ref);
	if (memcmp(dst, ref, bytes)) {
		fprintf(stderr, "incremental frame differs from full redraw\n");
		exit(1);
	}
	/* Output fingerprint for comparing serial and parallel builds. */
	uint32_t hash = 0;
	for (i = 0; i < w*h; ++i)
		hash = hash * 16777619u ^ ref[i];
	printf("pixels %08x\n", (unsigned)hash);
	free(ref);
	free(dst);
#undef DRAW
}

int main(void)
{
	int i;
	puts("Milliseconds per frame: all rows changed, one row changed, repeat");
	for (i = 0; i < 2; ++i) {
		test(1, 1, i, 1);
		test(768, 576, i, 1);
		test(1536, 1152, i, 1);
		test(1920, 1440, i, 1);
		test(2880, 2160, i, 1);
		test(3840, 2160, i, 1);
		test(799, 619, i, 2);
		test(799, 619, i, 0);
	}
#ifndef BASELINE
	SC1224_Shutdown();
#endif
	return 0;
}
