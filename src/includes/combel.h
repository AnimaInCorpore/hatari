/*
  Hatari - combel.h

  This file is distributed under the GNU General Public License, version 2
  or at your option any later version. Read the file gpl.txt for details.

  COMBEL, the Falcon030 memory controller: the ST-RAM scheduler its Memory
  Control Unit implements, and the CPU stalls that fall out of it.
*/

#ifndef HATARI_COMBEL_H
#define HATARI_COMBEL_H

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>

/* Clocks at 16 MHz that a burst of COMBEL_REFILL_LONGS long words, half of
 * Videl's FIFO, holds ST-RAM:
 * one for each of them and five for the row.  The same trace: accesses of the
 * 68030 and the Blitter that come to a full burst wait 22 clocks at most, those
 * that come to the line's last one, of 7, 12.  --videl-burst-cycles overrides
 * the 22. */
#define COMBEL_REFILL_LONGS		17
#define COMBEL_REFILL_CYCLES_DEFAULT	22

/* What Videl tells COMBEL about its appetite for source data.  Filled in by
 * videl.c, which owns the register semantics; COMBEL turns it into a refill
 * schedule and into CPU stalls. */
typedef struct {
	uint32_t line_cycles;		/* CPU cycles in one Videl scan line */
	uint32_t first_line;		/* first scan line that consumes source data */
	uint32_t lines;			/* scan lines that show data, per field */
	uint32_t longs_per_line;	/* 32-bit words of source data per line */
	int32_t  fill_start;		/* cycles from a line's start to the first request */
	int32_t  display_start;		/* cycles from a line's start to the FIFO's first word out */
	uint32_t display_cycles;	/* cycles the FIFO is drained for in a line */
} COMBEL_VIDEO_DEMAND;

/* Fast gate for the CPU bus path: true while a video refill schedule is armed,
 * i.e. while an ST-RAM access can be made to wait.  Not an instantaneous
 * "the bus is busy right now" flag -- ask Combel_StRam_Stall() for that. */
extern bool Combel_StRam_Contended;

extern void Combel_Reset(void);
extern void Combel_Video_SetDemand(const COMBEL_VIDEO_DEMAND *demand);
extern void Combel_Video_Idle(void);
extern int  Combel_StRam_Stall(uint64_t cycle, uint32_t addr);
/* For a caller that keeps ST-RAM's own time line (cpu/cpu030_timing.c): the
 * clock of the first burst Videl asks for at or after 'from' in this frame,
 * UINT64_MAX if there is none, and the clocks it takes.  Combel_Serial changes
 * with the schedule. */
extern uint64_t Combel_NextRefill(uint64_t from, int *clocks);
extern uint32_t Combel_Serial;
/* For the video counter (videl.c) */
extern int  Combel_Video_FirstBurst(int none);
extern uint32_t Combel_Video_Fetched(uint32_t clocks, bool *busy, bool *done);
extern void Combel_Info(FILE *fp, uint32_t dummy);

#endif /* HATARI_COMBEL_H */
