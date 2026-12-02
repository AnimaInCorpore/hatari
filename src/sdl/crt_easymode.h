/* Software crt-easymode pass for the Falcon's SC1224 RGB/TV presentation. */
#ifndef HATARI_CRT_EASYMODE_H
#define HATARI_CRT_EASYMODE_H

#include <stdint.h>

/* Draws the rows of dst whose video lines changed since the last call (all
 * of them after a geometry change or CRT_EasyMode_Invalidate()); returns
 * whether any was drawn, the first and last in *first_row / *last_row. */
int CRT_EasyMode_Process(uint32_t *dst, int dst_width, int dst_height,
                         const uint32_t *src, int src_width, int src_height,
                         int src_pitch, int zoom_x, int zoom_y,
                         int scans_per_line, int *first_row, int *last_row);

/* dst no longer holds the last output (a new buffer, or drawn over). */
void CRT_EasyMode_Invalidate(void);

#endif
