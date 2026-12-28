/*
  Hatari - combel.c

  This file is distributed under the GNU General Public License, version 2
  or at your option any later version. Read the file gpl.txt for details.

  COMBEL is the Falcon030's memory controller.  Its Memory Control Unit owns
  every ST-RAM access: it multiplexes the DRAM row/column addresses, serves
  the CPU and DMA, runs refresh, and loads display data into Videl.  Atari's
  Falcon030 Service Guide gives the arbitration order as

      Video  >  DMA  >  Refresh  >  Blitter

  and notes that only DMA and the Blitter arbitrate for the system bus in the
  normal manner -- video is not a BR/BG bus master, which is why modelling it
  as one would be wrong.

  Video service works by request, not by schedule: Videl drains its FIFO at
  the pixel rate, asserts VREQ when it needs more, and COMBEL answers by
  driving VLD and moving a burst of 32-bit words out of ST-RAM.  The video
  address counter lives in COMBEL, not in Videl.

  What is modelled here
  ---------------------
  The FIFO, as the list of bursts one line takes.  It is two bursts of 17 long
  words long.  Both halves are filled back to back before Videl begins to drain
  it, then each is refilled as soon as it is empty; the last burst of a line is
  as short as what is left of the line.  (The Videl asks once more for each half
  it empties after that; the request stands until the display ends and is never
  served.)  Three sources agree on it:
   - a logic analyzer on a Falcon030 (redpixel's captures,
     https://www.atari-forum.com/viewtopic.php?t=45254).  In 640x480 in 256
     colours every line has nine bursts of 17 long words and one of 7, 0, 25.0
     and 93.9 clocks of 16 MHz behind the first and then every 43.33, the time
     17 long words are shown.  Each keeps ST-RAM for its long words and five
     clocks more, so three are left between the first two: an access that waited
     gets in.  VREQ in 320x200 and 640x400i in 256 colours, ST medium and on a
     mono monitor has the same pattern: the first burst comes at HDB, the second
     25 to 26 clocks later, the third 17 long words into the display.  (A burst
     that crosses a 4 KB page of the DRAM takes three clocks more.  That is one
     in 80, and not modelled.);
   - the video counter of two Falcon030 (FALCREF 2.2, $ff8209 sampled along
     160-byte lines in 15 kHz modes).  It is on to the next long word and moves
     in steps of eight bytes: 72 behind the first burst, 144 behind the second,
     160 at the end, 24.6 samples of 13.8 clocks later;
   - where in the line reads of ST-RAM get dearer (f030probe's "prof" rows,
     eight modes on another Falcon).
  A line-doubled mode fetches a source line for each of the two lines that show
  it, there is no line buffer:
   - NemBench reads ST-RAM as fast in VGA 320x240 truecolor, doubled (3.706
     MB/s), as in 320x480 truecolor (3.677) or 640x480 in 256 colours (3.708),
     on a Falcon with a CT63.  With the bursts below its 320x240 rows in 16
     colours, 256 colours and truecolor all give 5.9 MB/s for a dark screen;
     one fetch for two lines would leave the last one 4.8;
   - the video counter goes back to the line's address for the second showing
     (FALCREF 2.2, "line doubling switched in the picture").
  Published shares of the bus that count such a line once are too low.

  videl.c takes the video counter from this list.

  What is not modelled
  --------------------
   - The other three clients here.  DMA sound, refresh and the Blitter's words
     are placed on ST-RAM's time line in cpu/cpu030_timing.c, between the
     68030's own bus cycles; it asks this file for the display's bursts.
   - A burst that had to wait for the bus (a CPU cycle that had begun) moves
     none of the others, and the video counter does not show it.
   - FIFO starvation as a *visible* effect.  A mode that outruns the memory
     subsystem is detected and logged here, but the display is still drawn as
     if the data had arrived.
   - The CLK32 domain as a domain of its own.  Everything here is in emulated
     CPU cycles.

  Acceptance
  ----------
  The bursts give a little more than two published figures, whose authors call
  them approximate:

   - Czuba (CT2 technical notes) puts 640x480 in 2 colours at 60 Hz at about
     4% of ST-RAM.  The model: 80 bytes per line is 20 longs, 30 cycles of a
     510-cycle line over 480 of 525 lines = 5.4% of the frame.
   - mikro puts 320x240 truecolor at 16.1%.  The model: 640 bytes per line is
     160 longs, 210 cycles of a 510-cycle VGA line over 240 of 525 lines
     = 18.8% of the frame.  (Both count each source line once.  A VGA monitor
     shows this mode line-doubled, which costs twice as much.)
*/

const char Combel_fileid[] = "Hatari combel.c";

#include <string.h>

#include "main.h"
#include "combel.h"
#include "configuration.h"
#include "log.h"
#include "m68000.h"
#include "stMemory.h"
#include "video.h"


#define MAX_BURSTS	32		/* 1023 words a line are 29 */

/* The bursts, derived from the demand Videl reports. */
static struct {
	bool     valid;
	uint32_t line_cycles;		/* CPU cycles in one Videl scan line */
	uint32_t first_line;		/* first scan line that consumes source data */
	uint32_t lines;			/* scan lines that show data */
	int32_t  first;			/* a line's first burst, from the line's start */
	uint32_t bursts;		/* bursts serving one line */
	uint32_t at[MAX_BURSTS];	/* when each comes, from the first one */
	uint32_t clocks[MAX_BURSTS];	/* cycles it holds ST-RAM */
	uint32_t longs[MAX_BURSTS + 1];	/* long words fetched before it */
	uint32_t ram_limit;		/* accesses below this address reach ST-RAM */
	bool     starving;		/* demand outruns what COMBEL can supply */
	uint64_t stall_calls;		/* ST-RAM accesses that consulted the schedule */
	uint64_t stalls;		/* CPU accesses made to wait, since reset */
	uint64_t stall_cycles;		/* cycles they waited, in total */
} Combel;

bool Combel_StRam_Contended;
uint32_t Combel_Serial;			/* counts the changes of the schedule */


void Combel_Reset(void)
{
	memset(&Combel, 0, sizeof(Combel));
	Combel_StRam_Contended = false;
}


/**
 * Videl is not asking for data (blanked, no display).
 */
void Combel_Video_Idle(void)
{
	if (Combel.valid)
	{
		LOG_TRACE(TRACE_VIDEL, "COMBEL: video idle, ST-RAM contention off\n");
		Combel_Serial++;
	}
	Combel.valid = false;
	Combel_StRam_Contended = false;
}


/* Clocks a burst of 'longs' long words holds ST-RAM, at the CPU's speed; 'per':
 * 17 of them at 16 MHz. */
static uint32_t Combel_BurstClocks(uint32_t longs, int per)
{
	int n = per > COMBEL_REFILL_LONGS ? (int)longs + per - COMBEL_REFILL_LONGS
					  : ((int)longs * per + COMBEL_REFILL_LONGS / 2) / COMBEL_REFILL_LONGS;

	return ((uint32_t)n << nCpuFreqShift) >> 1;
}


/**
 * Take Videl's data demand and turn it into the bursts COMBEL runs.
 */
void Combel_Video_SetDemand(const COMBEL_VIDEO_DEMAND *demand)
{
	static COMBEL_VIDEO_DEMAND last;
	static int last_burst, last_shift;
	static bool last_contention;
	uint32_t longs, n, t, lead, drained;
	int per = ConfigureParams.System.nVidelBurstCycles;
	bool starving = false;

	/* (called on every line: mostly nothing changed) */
	if (Combel.valid && memcmp(demand, &last, sizeof(last)) == 0
	    && last_burst == per && last_shift == nCpuFreqShift
	    && last_contention == ConfigureParams.System.bVidelBusContention
	    && Combel.ram_limit == STRamEnd)
		return;
	last = *demand;
	last_burst = per;
	last_shift = nCpuFreqShift;
	last_contention = ConfigureParams.System.bVidelBusContention;
	Combel_Serial++;
	Combel.valid = false;
	Combel_StRam_Contended = false;

	longs = demand->longs_per_line;
	if (demand->line_cycles < 16 || longs == 0 || demand->display_cycles == 0
	    || demand->lines == 0)
		return;
	if (per < 1)
		per = COMBEL_REFILL_CYCLES_DEFAULT;

	/* COMBEL fronts the whole ST-RAM array, all 14 MB of it on an expanded
	 * board -- not just the 4 MB a stock Falcon ships.  TT-RAM is the CPU's
	 * alone and never reaches this path anyway (CE_MEMBANK_FAST32). */
	Combel.ram_limit = STRamEnd;

	Combel.line_cycles = demand->line_cycles;
	Combel.first_line = demand->first_line;
	Combel.lines = demand->lines;
	Combel.first = demand->fill_start;
	lead = demand->display_start - demand->fill_start;

	Combel.longs[0] = 0;
	for (n = 0, t = 0; n < MAX_BURSTS && Combel.longs[n] < longs; n++) {
		uint32_t got = Combel.longs[n], next = got + COMBEL_REFILL_LONGS;

		if (next > longs)
			next = longs;
		if (n > 0) {
			/* Three clocks between the first two.  Another client
			 * gets in there, the counter is often read then. */
			t += Combel.clocks[n - 1] + (n == 1 ? (3 << nCpuFreqShift) >> 1 : 1);
			/* Half the FIFO has to be drained first.  (The first
			 * two bursts fill it, before the drain starts.) */
			if (got > COMBEL_REFILL_LONGS) {
				uint32_t ask = lead + (uint32_t)((uint64_t)(got - COMBEL_REFILL_LONGS)
				                                 * demand->display_cycles / longs);
				if (t < ask)
					t = ask;
			}
		}
		Combel.longs[n + 1] = next;
		Combel.at[n] = t;
		Combel.clocks[n] = Combel_BurstClocks(next - got, per);

		/* A mode can ask for data faster than COMBEL can fetch it.  The
		 * bursts then follow each other without a pause and the FIFO runs
		 * dry; what does not fit before the next line's is not fetched. */
		if (t + Combel.clocks[n] >= Combel.line_cycles) {
			starving = true;
			break;
		}
		drained = t > lead ? (uint32_t)((uint64_t)(t - lead) * longs / demand->display_cycles) : 0;
		if (drained > got)
			starving = true;
	}
	Combel.bursts = n;
	if (n == 0)
		return;

	if (starving && !Combel.starving)
		Log_Printf(LOG_WARN, "COMBEL: video mode outruns ST-RAM, Videl FIFO starves: "
			   "%u longs wanted per line, %u fetched.  The display is "
			   "still drawn intact.\n",
			   longs, Combel.longs[n]);
	Combel.starving = starving;

	Combel.valid = true;
	Combel_StRam_Contended = ConfigureParams.System.bVidelBusContention
		&& ConfigureParams.System.nVidelBurstCycles > 0 && Combel.ram_limit != 0;

	LOG_TRACE(TRACE_VIDEL, "COMBEL: %u bursts for %u longs from %+d, the third at %+d, the last at %+d, "
		  "%u-cycle line, lines %u..%u\n",
		  n, longs, Combel.first, Combel.first + (int)Combel.at[n > 2 ? 2 : n - 1],
		  Combel.first + (int)Combel.at[n - 1], Combel.line_cycles, Combel.first_line,
		  Combel.first_line + Combel.lines);
}


/* 'cycle' from the first burst of the frame; negative: before it, or no frame */
static int64_t Combel_Position(uint64_t cycle)
{
	int64_t rel = (int64_t)(cycle - VBL_ClockCounter);

	if (rel < 0 || rel > 0x40000000)		/* no usable frame anchor */
		return -1;
	return rel - (int64_t)Combel.first_line * Combel.line_cycles - Combel.first;
}


/**
 * Cycles a 68030 ST-RAM access starting at 'cycle' has to wait for COMBEL to
 * finish the Videl burst it is running.  'cycle' is an absolute
 * CyclesGlobalClockCounter value at the emulated CPU clock, 'addr' the
 * physical address.  Accesses that the caches absorb, and accesses to TT-RAM
 * or I/O, never get here.
 */
int Combel_StRam_Stall(uint64_t cycle, uint32_t addr)
{
	int64_t rel;
	uint32_t d, n;

	Combel.stall_calls++;
	if (addr >= Combel.ram_limit)
		return 0;

	rel = Combel_Position(cycle);
	if (rel < 0 || rel / Combel.line_cycles >= Combel.lines)
		return 0;
	d = rel % Combel.line_cycles;

	for (n = 0; n < Combel.bursts && d >= Combel.at[n]; n++) {
		uint32_t end = Combel.at[n] + Combel.clocks[n];

		if (d < end) {
			Combel.stalls++;
			Combel.stall_cycles += end - d;
			return (int)(end - d);
		}
	}

	return 0;
}


/**
 * Where a line's first burst comes, from the line's start; 'none' if there
 * is no schedule.
 */
int Combel_Video_FirstBurst(int none)
{
	return Combel.valid ? Combel.first : none;
}


/* The counter when 'longs' of a line are fetched: it is on to the next one, in
 * steps of eight bytes, and stops at the line's end. */
static uint32_t Combel_Counter(uint32_t longs)
{
	uint32_t c = (4 * longs + 4 + 7) & ~7u, end = 4 * Combel.longs[Combel.bursts];

	return c < end ? c : end;
}

/**
 * Where in the line COMBEL's video counter stands 'clocks' after the line's
 * first burst began, in bytes.  *busy: a burst is running (the counter shows two
 * bytes more when none is, or none has got to its data yet).  *done: that was the
 * last one.
 */
uint32_t Combel_Video_Fetched(uint32_t clocks, bool *busy, bool *done)
{
	uint32_t n, in, longs, setup;

	*busy = false;
	*done = true;
	if (!Combel.valid)
		return 0;

	for (n = 0; n < Combel.bursts && clocks >= Combel.at[n] + Combel.clocks[n]; n++)
		;
	if (n == Combel.bursts)
		return 4 * Combel.longs[n];
	*done = false;
	if (clocks < Combel.at[n])
		return Combel_Counter(Combel.longs[n]);

	/* In a burst: the row's setup, then a long word a clock at 16 MHz */
	longs = Combel.longs[n + 1] - Combel.longs[n];
	in = ((clocks - Combel.at[n]) << 1) >> nCpuFreqShift;
	setup = (Combel.clocks[n] << 1) >> nCpuFreqShift;
	setup = setup > longs ? setup - longs : 0;
	*busy = n > 0 || in < 3 || in >= setup;
	if (n == 0 && in < 3)
		return 0;
	in = in > setup ? in - setup : 0;
	return Combel_Counter(Combel.longs[n] + (in < longs ? in : longs));
}


uint64_t Combel_NextRefill(uint64_t from, int *clocks)
{
	int64_t pos;
	uint32_t line = 0, n = 0;

	if (!Combel_StRam_Contended || (from > VBL_ClockCounter && from - VBL_ClockCounter > 0x40000000))
		return UINT64_MAX;

	pos = from > VBL_ClockCounter ? Combel_Position(from) : -1;
	if (pos > 0) {
		uint32_t d;

		if (pos / Combel.line_cycles >= Combel.lines)
			return UINT64_MAX;
		line = pos / Combel.line_cycles;
		d = pos % Combel.line_cycles;
		while (n < Combel.bursts && Combel.at[n] < d)
			n++;
		if (n == Combel.bursts) {
			line++;
			n = 0;
		}
	}
	if (line >= Combel.lines)
		return UINT64_MAX;

	*clocks = Combel.clocks[n];
	return VBL_ClockCounter + (int64_t)Combel.first_line * Combel.line_cycles + Combel.first
	       + (uint64_t)line * Combel.line_cycles + Combel.at[n];
}


void Combel_Info(FILE *fp, uint32_t dummy)
{
	uint32_t n, held = 0;

	fprintf(fp, "ST-RAM contention : %s\n", Combel_StRam_Contended ? "on" : "off");
	fprintf(fp, "Client priority   : video > DMA > refresh > blitter\n");
	if (!Combel.valid)
		return;

	fprintf(fp, "Videl scan line   : %u cycles, %u lines read from line %u on\n",
		Combel.line_cycles, Combel.lines, Combel.first_line);
	fprintf(fp, "Bursts            :");
	for (n = 0; n < Combel.bursts; n++) {
		fprintf(fp, " %+d:%u/%u", Combel.first + (int)Combel.at[n],
			Combel.longs[n + 1] - Combel.longs[n], Combel.clocks[n]);
		held += Combel.clocks[n];
	}
	fprintf(fp, "\n                    (cycle in the line:longs/cycles)\n");
	fprintf(fp, "ST-RAM held       : %u cycles per line\n", held);
	fprintf(fp, "Charged so far    : %llu accesses stalled, %llu cycles\n",
		(unsigned long long)Combel.stalls,
		(unsigned long long)Combel.stall_cycles);
	if (Combel.starving)
		fprintf(fp, "FIFO              : STARVING (the bursts cannot keep up with the pixels)\n");
}
