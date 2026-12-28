/*
 * MC68030 instruction and bus timing.  See cpu030_timing.h.
 *
 * Time is absolute, in CPU clocks (CyclesGlobalClockCounter plus currcycle).
 * Two lines of it are kept from one instruction to the next:
 *
 *   exec.free   the execution unit can start the next instruction
 *   exec.end    the last instruction's nominal end, or the end of the bus
 *               operation it left running: the difference is its tail
 *   bus.free    the bus controller has finished its last operation
 *
 * An instruction starts at max(exec.free, exec.end - head), or at exec.free if
 * its head covers all of it, whose unused tail then goes to the next one
 * (MC68030UM 11.2).  Heads, tails and clocks come from the manual's tables:
 * table68k's operation data (11.6.x, as WinUAE transcribed them), the
 * effective-address tables of gencpu.c (11.6.1-11.6.5), the MOVE table
 * (11.6.6) and what is listed in build_model().
 *   A read is asked for two clocks before its table time ends, the execution
 * unit waits for its data.  A write is asked for two clocks before the
 * instruction's nominal end and posted: the unit waits for the bus to take it,
 * not for it to finish.
 *
 * Measured, not in the manual (f030probe 2026-11-23/24 on one Falcon030,
 * FALCREF 2.2's reports of two others, and a logic analyzer's captures of a
 * fourth's bus; F030Arcade f030probe/PROGRESS.md and f030probe/la/README.md):
 *   - Bus cycles are whole CPU clocks long: devs[] below.  Between two
 *     operations the bus may rest a clock: bus_gaps[].
 *   - Refresh, the Videl and DMA sound take ST-RAM time only when an access is
 *     waiting for it.
 *   - A data-cache hit saves a clock and lets the whole effective address
 *     overlap.  On a miss the unit has the operand after its own bus cycles,
 *     the rest of the long word is filled behind it, and a later operand that
 *     starts in that long word waits for the end of the fill.
 *   - The instruction pipe holds three words, asks for the next long word
 *     three clocks before an instruction ends, and drops what has not reached
 *     the bus when a branch is taken.  A branch asks for two words of its
 *     target, the instruction there for the third.  How far a one-word Bcc or
 *     RTS reads ahead: cpu030t_instruction_begin().
 */

#include "sysconfig.h"
#include "sysdeps.h"

#include "main.h"
#include "hatari-glue.h"
#include "log.h"
#include "options_cpu.h"
#include "memory.h"
#include "newcpu.h"
#include "readcpu.h"
#include "events.h"
#include "configuration.h"
#include "cpu030_timing.h"
#include "stMemory.h"
#include "crossbar.h"
#include "combel.h"
#include "blitter.h"
#include "video.h"
#include "clocks_timings.h"
#include "m68000.h"
#include "cpummu030.h"

bool cpu030t_enabled;
bool cpu030t_placing;
bool cpu030t_in_access;
int cpu030t_split;

static bool falcon;

/* ---- the clock ---- */

static inline evt_t clock_now(void)
{
	return (evt_t)CyclesGlobalClockCounter + currcycle / cpucycleunit;
}

static inline void clock_set(evt_t t)
{
	evt_t d = t - (evt_t)CyclesGlobalClockCounter;

	currcycle = d > 0 ? d * cpucycleunit : 0;
}

static inline evt_t later(evt_t a, evt_t b)
{
	return a > b ? a : b;
}

/* ---- instruction data ---- */

enum { K_NONE, K_PLAIN, K_BCC, K_DBCC, K_MOVEMR, K_MOVEMW, K_RTE, K_RTS, K_JSR,
       K_MULL, K_DIVUW, K_DIVSW, K_DIVL };

struct t030 {
	uae_u8 kind;
	bool flow;			/* the next instruction is somewhere else */
	bool ea_read;			/* the EA part reads its operand (rule 1a) */
	uae_u8 head_add;		/* op head added to the EA head (gencpu's SETCE020H) */
	uae_s16 ea_h, ea_t, ea_c;	/* effective address part */
	uae_s16 op_h, op_t, op_c;	/* operation part */
};

static struct t030 *model;

/* Per-mode (h, t, c) triples, indexed by amodes. */
struct htc { int h, t, c, oph; };

static struct htc fea(amodes m, wordsizes sz)
{
	switch ((int)m) {
	case Aind: return (struct htc){ 1, 1, 3, 0 };
	case Aipi: return (struct htc){ 0, 1, 3, 0 };
	case Apdi: return (struct htc){ 2, 2, 4, 0 };
	case Ad8r: case PC8r: return (struct htc){ 4, 2, 6, 0 };
	case Ad16: case PC16: return (struct htc){ 2, 2, 4, 0 };
	case absw: return (struct htc){ 2, 2, 4, 0 };
	case absl: return (struct htc){ 1, 0, 4, 0 };
	case imm: case imm0: case imm1: case imm2:
		return sz == sz_long ? (struct htc){ 4, 0, 4, 0 } : (struct htc){ 2, 0, 2, 0 };
	/* immi is a quick immediate inside the opcode word (MOVEQ, ADDQ, ...):
	 * nothing to fetch */
	default: return (struct htc){ 0, 0, 0, 0 };
	}
}

static struct htc fiea(amodes m, wordsizes sz)
{
	bool l = sz == sz_long;
	switch ((int)m) {
	case Dreg: case Areg: return l ? (struct htc){ 4, 0, 4, 1 } : (struct htc){ 2, 0, 2, 1 };
	case Aind: return l ? (struct htc){ 1, 0, 4, 0 } : (struct htc){ 1, 1, 3, 0 };
	case Aipi: return l ? (struct htc){ 4, 1, 7, 0 } : (struct htc){ 2, 1, 5, 0 };
	case Apdi: return l ? (struct htc){ 2, 0, 4, 0 } : (struct htc){ 2, 2, 4, 0 };
	case Ad8r: case PC8r: return l ? (struct htc){ 8, 2, 10, 0 } : (struct htc){ 6, 2, 8, 0 };
	case Ad16: case PC16: return l ? (struct htc){ 4, 0, 6, 0 } : (struct htc){ 2, 0, 4, 0 };
	case absw: return l ? (struct htc){ 6, 2, 8, 0 } : (struct htc){ 4, 2, 6, 0 };
	case absl: return l ? (struct htc){ 5, 0, 8, 0 } : (struct htc){ 3, 0, 6, 0 };
	default: return (struct htc){ 0, 0, 0, 0 };
	}
}

static struct htc ciea(amodes m, wordsizes sz)
{
	bool l = sz == sz_long;
	switch ((int)m) {
	case Dreg: case Areg: case Aind: case Apdi:
		return l ? (struct htc){ 4, 0, 4, 1 } : (struct htc){ 2, 0, 2, 1 };
	case Aipi: return l ? (struct htc){ 4, 0, 6, 0 } : (struct htc){ 2, 0, 4, 0 };
	case Ad8r: case PC8r: return l ? (struct htc){ 8, 0, 8, 1 } : (struct htc){ 6, 0, 6, 1 };
	case Ad16: case PC16: case absw:
		return l ? (struct htc){ 6, 0, 6, 1 } : (struct htc){ 4, 0, 4, 1 };
	case absl: return l ? (struct htc){ 8, 0, 8, 1 } : (struct htc){ 6, 0, 6, 1 };
	default: return (struct htc){ 0, 0, 0, 0 };
	}
}

static struct htc cea(amodes m)
{
	switch ((int)m) {
	case Aind: return (struct htc){ 2, 0, 2, 1 };
	case Aipi: return (struct htc){ 0, 0, 2, 0 };
	case Apdi: return (struct htc){ 2, 0, 2, 1 };
	case Ad8r: case PC8r: return (struct htc){ 4, 0, 4, 1 };
	case Ad16: case PC16: case absw: return (struct htc){ 2, 0, 2, 1 };
	case absl: return (struct htc){ 4, 0, 4, 1 };
	default: return (struct htc){ 0, 0, 0, 0 };
	}
}

static struct htc jea(amodes m)
{
	switch ((int)m) {
	case Aind: case absw: case absl: return (struct htc){ 2, 0, 2, 1 };
	case Ad16: case PC16: return (struct htc){ 4, 0, 4, 1 };
	case Ad8r: case PC8r: return (struct htc){ 6, 0, 6, 1 };
	default: return (struct htc){ 0, 0, 0, 0 };
	}
}

static bool isreg(amodes m) { return m == Dreg || m == Areg; }
static bool isimm(amodes m) { return m >= imm && m <= immi; }

/* MC68030UM 11.6.6: MOVE destination part; reg = the source needs no bus: a
 * register, or an immediate value (FALCREF: move.l #n,(An)+ runs at the
 * register row's pace, 1.5 clocks under the memory row's). */
static struct htc move_dest(amodes d, bool reg)
{
	switch ((int)d) {
	case Dreg: case Areg: return reg ? (struct htc){ 2, 0, 2, 0 } : (struct htc){ 0, 0, 2, 0 };
	case Aind: return reg ? (struct htc){ 0, 1, 3, 0 } : (struct htc){ 2, 0, 4, 0 };
	case Aipi: return reg ? (struct htc){ 0, 1, 3, 0 } : (struct htc){ 2, 0, 4, 0 };
	case Apdi: return reg ? (struct htc){ 0, 2, 4, 0 } : (struct htc){ 2, 0, 4, 0 };
	case Ad16: case absw: return (struct htc){ 2, 0, 4, 0 };
	case absl: return (struct htc){ 0, 0, 6, 0 };
	case Ad8r: return (struct htc){ 4, 0, 6, 0 };
	default: return (struct htc){ 0, 0, 0, 0 };
	}
}

/* What table68k has no data for, or not the hardware's: MC68030UM 11.6.7,
 * 11.6.10, 11.6.12-11.6.14.  The multiplications and divisions are FALCREF's
 * (register operands): the manual has 28 / 44 for a word / long product and
 * 56 / 90 and 44 / 78 for the divisions, as maxima. */
static bool model_extra(const struct instr *in, struct t030 *t, struct htc *e, struct htc *o)
{
	bool reg = isreg(in->dmode);
	int c = 0;

	t->kind = K_PLAIN;
	switch (in->mnemo) {
	case i_NOP:			/* no head: it waits for a posted write to end */
		o->c = 2;
		return true;
	case i_JSR:
		t->kind = K_JSR;
		*e = jea(in->smode);
		o->c = 4;
		return true;
	case i_BSR:
		t->kind = K_JSR;
		*o = (struct htc){ 2, 0, 6, 0 };
		return true;
	case i_MVMEL:
		t->kind = K_MOVEMR;
		*e = ciea(in->dmode, sz_word);
		o->h = 2;
		return true;
	case i_MVMLE:
		t->kind = K_MOVEMW;
		*e = ciea(in->dmode, sz_word);
		o->h = 2;
		o->c = in->dmode == Apdi ? 4 : 6;	/* to the first write */
		return true;
	case i_MULU: case i_MULS:
		*e = fea(in->smode, sz_word);
		*o = (struct htc){ 2, 0, 26, 0 };
		return true;
	case i_DIVU:
		t->kind = K_DIVUW;
		*e = fea(in->smode, sz_word);
		*o = (struct htc){ 2, 0, 44, 0 };
		return true;
	case i_DIVS:
		t->kind = K_DIVSW;
		*e = fea(in->smode, sz_word);
		*o = (struct htc){ 2, 0, 54, 0 };
		return true;
	case i_MULL: case i_DIVL:
		t->kind = in->mnemo == i_MULL ? K_MULL : K_DIVL;
		if (!reg)
			*e = isimm(in->dmode) ? fea(imm, sz_long) : fiea(in->dmode, sz_word);
		*o = (struct htc){ 2, 0, in->mnemo == i_MULL ? 44 : 80, 0 };
		return true;
	case i_ORSR: case i_ANDSR: case i_EORSR:
		*o = (struct htc){ 4, 0, 12, 0 };
		return true;
	case i_MVPRM:			/* (the later bytes' two clocks each come with their writes) */
		*o = (struct htc){ 4, 0, 8, 0 };
		return true;
	case i_MVPMR:
		*o = (struct htc){ 2, 0, in->size == sz_long ? 14 : 10, 0 };
		return true;
	case i_MOVES:
		*e = ciea(in->dmode, sz_word);
		*o = (struct htc){ 2, 0, 6, 0 };
		return true;
	case i_CHK:
		*e = fea(in->smode, in->size);
		*o = (struct htc){ isreg(in->smode) ? 8 : 0, 0, 8, 0 };
		return true;
	case i_CHK2:
		*e = ciea(in->dmode, sz_word);
		*o = (struct htc){ 2, 0, 18, 0 };
		return true;
	case i_CAS:
		*e = fiea(in->dmode, sz_word);
		*o = (struct htc){ 1, 0, 13, 0 };
		return true;
	case i_TRAPV: case i_TRAPcc:	/* (not taken) */
		*o = (struct htc){ 4, 0, 4, 0 };
		return true;
	case i_TRAP:			/* cpu030t_exception_end() has all of it */
		return true;
	case i_BFTST: c = reg ? 8 : 10; break;
	case i_BFEXTU: case i_BFEXTS: c = reg ? 10 : 12; break;
	case i_BFCHG: case i_BFCLR: case i_BFSET: c = 14; break;
	case i_BFINS: c = reg ? 12 : 16; break;
	case i_BFFFO: c = reg ? 20 : 22; break;
	default:
		return false;
	}
	/* bit fields */
	if (!reg)
		*e = ciea(in->dmode, sz_word);
	*o = (struct htc){ reg ? c : 6, 0, c, 0 };
	return true;
}

static void build_model(void)
{
	int opc;

	model = calloc(65536, sizeof *model);
	if (!model)
		return;
	for (opc = 0; opc < 65536; opc++) {
		struct instr *in = &table68k[opc];
		struct t030 *t = &model[opc];
		struct htc e = { 0, 0, 0, 0 }, o = { 0, 0, 0, 0 };

		if (in->mnemo == i_ILLG || in->clev > 3)
			continue;
		t->kind = K_PLAIN;
		switch (in->mnemo) {
		case i_Bcc:
			t->kind = K_BCC;
			continue;
		case i_DBcc:
			t->kind = K_DBCC;
			continue;
		case i_RTE:
			t->kind = K_RTE;
			break;
		case i_RTS:
			t->kind = K_RTS;
			break;
		case i_MOVE:
		case i_MOVEA:
			/* MOVEQ is MOVE.L with a quick immediate: the manual's
			 * MOVEQ row (2, head 2) is MOVE Rn,Dn's */
			if (!isreg(in->smode) && in->smode != immi) {
				e = fea(in->smode, in->size);
				t->ea_read = !isimm(in->smode);
			}
			o = move_dest(in->dmode, isreg(in->smode) || isimm(in->smode));
			break;
		case i_ADDA:
		case i_SUBA:
		case i_CMPA:
			/* 11.6.8: Rn,An head 4 (.W) or 2 (.L; CMPA.L 4);
			 * EA,An head 0; CC 4 (.W) or 2 (.L); CMPA 4.
			 * (table68k has the heads the wrong way round) */
			o.c = (in->size == sz_long && in->mnemo != i_CMPA) ? 2 : 4;
			if (isreg(in->smode)) {
				o.h = o.c;
			} else {
				e = fea(in->smode, in->size);
				t->ea_read = !isimm(in->smode);
			}
			break;
		default:
			if (model_extra(in, t, &e, &o)) {
				t->ea_read = e.c > 0 && !isimm(in->smode)
					&& (in->mnemo == i_MULU || in->mnemo == i_MULS || in->mnemo == i_DIVU
					    || in->mnemo == i_DIVS || in->mnemo == i_CHK);
				if (in->mnemo == i_MULL || in->mnemo == i_DIVL || in->mnemo == i_CAS)
					t->ea_read = !isreg(in->dmode) && !isimm(in->dmode);
				break;
			}
			if (in->clocks <= 0 && in->head <= 0 && in->tail <= 0 && !in->fetchmode) {
				t->kind = K_NONE;	/* no data: FPU, MMU, CAS2 */
				continue;
			}
			o = (struct htc){ in->head < 0 ? 0 : in->head, in->tail, in->clocks, 0 };
			switch (in->fetchmode) {
			case 1:		/* fea */
				if (isimm(in->smode) || isreg(in->smode) || in->smode == am_unknown) {
					e = fea(in->dmode, in->size);
					t->ea_read = !isimm(in->dmode);
				} else {
					e = fea(in->smode, in->size);
					t->ea_read = true;
				}
				break;
			case 2: e = cea(in->smode); break;
			case 3: e = fiea(in->dmode, in->size); t->ea_read = !isreg(in->dmode); break;
			case 4: e = ciea(in->dmode, in->size); break;
			case 5: e = jea(in->smode); break;
			}
			break;
		}
		if (e.c == 0)
			t->ea_read = false;
		t->flow = in->mnemo == i_JMP || in->mnemo == i_JSR || in->mnemo == i_BSR || in->mnemo == i_RTS
			|| in->mnemo == i_RTE || in->mnemo == i_RTR || in->mnemo == i_RTD;
		t->ea_h = e.h; t->ea_t = e.t; t->ea_c = e.c;
		t->head_add = e.oph;
		t->op_h = o.h; t->op_t = o.t; t->op_c = o.c;
	}
}

/* ---- the state kept between instructions ---- */

static struct { evt_t free, end; } exec;
static struct {
	evt_t free; int gap;
	int kind;		/* the last operation: enum below */
	bool ram;
	evt_t device;		/* the last cycle with a turn ended */
	evt_t before;		/* the operation before the last one ended */
} bus;

/* The instruction being run (cpu030t_placing). */
static struct {
	const struct t030 *t;
	uaecptr pc;
	int length;
	bool placed;		/* its start is known */
	evt_t start;
	evt_t ea_end;		/* end of the EA part, waits included */
	int ea_t, ea_wait;
	evt_t cur;		/* where the operation's next read is asked for */
	int op_c, op_wait;
	evt_t op_end;		/* nominal end; valid once it wrote */
	evt_t last;		/* its last bus operation ends */
	int reads, writes;
	evt_t need, need_all;	/* its first word, all its words are in the pipe */
	uae_u32 value;		/* last operand read */
	uae_u32 dividend, divisor;
} in;

/* An operand on its way through the data cache. */
static struct { bool on, second; uaecptr addr; int size, accesses; } operand;

/* The last long word read into the data cache: it can be used when it is whole. */
static struct { uaecptr addr; evt_t end; } fill;

/* The lines whose tags the data cache holds.  A write that allocates leaves
 * its tag even where the core's cache has no use for it: one that is not a
 * whole long word makes no valid entry. */
static uae_u32 dtags[16];

/* The MMU's table search before an access of the running instruction. */
static struct { bool on; evt_t extra; } walk;

/* The instruction pipe and the 68030's instruction cache tags as the bus
 * would have filled them (the core fetches ahead by other rules). */
#define PIPE_PENDING 8
static struct {
	uaecptr next;			/* the instruction that follows */
	uaecptr target;			/* the same, if it was branched to */
	uaecptr high;			/* highest long word asked for */
	int pending;
	struct { uaecptr addr; evt_t ask; } pend[PIPE_PENDING];
	struct { uaecptr addr; evt_t at; } ready[4];
	int nready;
	evt_t last_ready;
	uaecptr from;			/* where the core's last fetch went on the bus */
	bool cachable;
	evt_t ask;			/* when the next instruction's third word is asked for */
} ipipe;
static struct { uae_u32 tag; uae_u8 valid; } itags[16];

/* An exception being processed. */
static struct {
	bool done;
	evt_t start, bus;
	int reads;
} ex;

static bool trace_on;
/* HATARI_CPU030_TIMING_TRACE=opcode,count (hex, decimal; 10000: exceptions, 20000: all), or opcode,count,1:
 * the 'count' instructions from the first with that opcode on; opcode,count,1,n: from the one after n of them */
static int trace_opcode = -1, trace_left, trace_run, trace_skip;

/* The clock jumped under the running instruction (a Blitter pass inside a
 * register write, or its cycles given back): so does everything relative. */
static void shift(evt_t d)
{
	int i;

	exec.free += d; exec.end += d; bus.free += d;
	in.start += d; in.ea_end += d; in.cur += d; in.op_end += d; in.last += d;
	in.need += d; in.need_all += d;
	ex.start += d; fill.end += d;
	for (i = 0; i < ipipe.pending; i++)
		ipipe.pend[i].ask += d;
	ipipe.ask += d;
	for (i = 0; i < 4; i++)
		ipipe.ready[i].at += d;
	ipipe.last_ready += d;
}

/* ---- ST-RAM: refresh, Videl and DMA sound ---- */

/* Clocks at 16 MHz.  A refresh every 192 (12 us) that takes 6, as a logic
 * analyzer shows it on a Falcon's bus; the Videl's bursts, COMBEL's schedule
 * and length; 11 a long word of DMA sound, fitted to f030probe's section 8
 * (one track played, 98 and 197 KB/s; more tracks and recording are not
 * measured and are charged at the same price).  Playback runs at its sample
 * rate; what the crossbar records, or plays in handshake with the DSP, is
 * charged as it moves: the DSP decides when a word goes.
 * Each asks for the ST-RAM at its time, is served before the CPU, and costs
 * the CPU nothing if no access is waiting.
 * HATARI_F030_STEAL=refresh,sound,period refits. */
static int steal_refresh = 6, steal_sound = 11, refresh_period = 192;

static struct {
	evt_t busy;		/* the last access or theft ends */
	evt_t next;		/* the first of the three below */
	evt_t refresh, refill, sound;
	int refill_clocks;
	uae_u64 frame;		/* the schedule the refills come from */
	uae_u32 serial;
	uae_u32 sound_frac;
	evt_t sound_check;
	bool odd;
} ram;

#define NEVER	((evt_t)1 << 60)

/* Long words the DMA moved without a rate, waiting for their turn */
#define MOVED	1024
static struct {
	evt_t at[MOVED];
	unsigned int head, tail;
	int bytes[2];
} moved;

static inline int slow_clocks(int c)	/* 16 MHz clocks at the CPU's speed */
{
	if (nCpuFreqShift == 0) {
		ram.odd = !ram.odd;
		return (c + ram.odd) >> 1;
	}
	return nCpuFreqShift == 2 ? c << 1 : c;
}

static void ram_plan(void)
{
	ram.next = ram.refresh < ram.refill ? ram.refresh : ram.refill;
	if (ram.sound < ram.next)
		ram.next = ram.sound;
	if (moved.head != moved.tail && moved.at[moved.tail % MOVED] < ram.next)
		ram.next = moved.at[moved.tail % MOVED];
}

void cpu030t_dma_moved(int channel, int bytes)
{
	if (!cpu030t_enabled || !steal_sound)
		return;
	moved.bytes[channel] += bytes;
	if (moved.bytes[channel] < 4)
		return;
	moved.bytes[channel] -= 4;
	if (moved.head - moved.tail == MOVED)	/* the bus has been idle for long */
		moved.tail++;
	moved.at[moved.head++ % MOVED] = CyclesGlobalClockCounter;
	ram_plan();
}

static void ram_next_refill(evt_t from)
{
	uae_u64 at = Combel_NextRefill(from > 0 ? from : 0, &ram.refill_clocks);

	ram.refill = at == UINT64_MAX ? NEVER : (evt_t)at;
}

static void ram_next_sound(evt_t from)
{
	uae_u32 rate = Crossbar_DmaByteRate();
	uae_u64 step;

	if (!rate || !steal_sound) {		/* look again in a while */
		ram.sound = NEVER;
		ram.sound_check = from + 1000;
		return;
	}
	step = ((uae_u64)MachineClocks.CPU_Freq_Emul * 4 << 8) / rate + ram.sound_frac;
	ram.sound = from + (evt_t)(step >> 8);
	ram.sound_frac = step & 0xff;
}

static void ram_resync(evt_t t)
{
	int period = nCpuFreqShift == 0 ? refresh_period / 2 : refresh_period << (nCpuFreqShift - 1);

	if (ram.busy > t || ram.busy < t - 1000)
		ram.busy = t;
	ram.refresh = t - t % period;
	moved.tail = moved.head;
	ram_next_refill(t - 40);
	ram_next_sound(t);
	ram_plan();
}

static void ram_serve(void)
{
	evt_t at = ram.next;
	int clocks;

	if (ram.busy < at)
		ram.busy = at;
	if (at == ram.refill) {
		clocks = ram.refill_clocks;
		ram_next_refill(at + 1);
	} else if (at == ram.sound) {
		clocks = slow_clocks(steal_sound);
		ram_next_sound(at);
	} else if (moved.head != moved.tail && at == moved.at[moved.tail % MOVED]) {
		clocks = slow_clocks(steal_sound);
		moved.tail++;
	} else {
		clocks = slow_clocks(steal_refresh);
		ram.refresh += nCpuFreqShift == 0 ? refresh_period / 2 : refresh_period << (nCpuFreqShift - 1);
	}
	ram.busy += clocks;
	ram_plan();
}

/* The clock at which ST-RAM takes an access asked for at t. */
static inline evt_t ram_wait(evt_t t)
{
	if (VBL_ClockCounter != ram.frame || Combel_Serial != ram.serial) {
		ram.frame = VBL_ClockCounter;
		ram.serial = Combel_Serial;
		ram_next_refill(t - 40);
		ram_plan();
	}
	if (t > ram.sound_check && ram.sound == NEVER) {
		ram_next_sound(t);
		ram_plan();
	}
	if (t - ram.next > 4000)
		ram_resync(t);
	while (ram.next <= later(t, ram.busy))
		ram_serve();
	return later(t, ram.busy);
}

/* The Blitter takes the ST-RAM at 'at' for 'clocks': how long it has to wait. */
int cpu030t_blitter_wait(uae_u64 at, int clocks)
{
	evt_t t = ram_wait((evt_t)at);

	ram.busy = t + clocks;
	return (int)(t - (evt_t)at);
}

/* ---- the bus ---- */

/* Port width in bytes, clocks a bus cycle, dead clocks between an operation
 * and its neighbours (none on either side of a device that has none), cycles
 * that end on the grid of the device's own clock (4 MHz), and the least
 * from one cycle's end to the next one's: the MFP wants to be deselected for
 * one of its clocks.  All at 16 MHz.  At 8 MHz a cycle that is longer than the
 * RAM's takes half as many and one more: a ROM cycle 4, the
 * MFP's 6 or 7, its acknowledge 11 or 12 in the analyzer's capture. */
struct dev { uae_u32 lo, hi; uae_u8 port, clocks, gap, grid, turn; };

static const struct dev dev_stram = { 0, 0, 2, 4, 1, 0 };
static const struct dev dev_rom   = { 0, 0, 2, 5, 1, 0 };
static const struct dev dev_io    = { 0, 0, 2, 4, 1, 0 };	/* IDE is a guess */
static const struct dev dev_fast  = { 0, 0, 4, CPU020_MEM_CYCLE, 0, 0 };
static const struct dev dev_ram32 = { 0, 0, 4, 4, 0, 0 };
static const struct dev devs[] = {
	{ 0xff8600, 0xff860f, 2, 12, 1, 0 },	/* FDC / DMA */
	{ 0xff8800, 0xff88ff, 2, 10, 1, 0 },	/* YM2149 */
	{ 0xff8900, 0xff89ff, 2,  6, 1, 0 },	/* DMA sound, crossbar (FALCREF's two Falcons; 5 on f030probe's) */
	{ 0xff8c80, 0xff8cff, 2, 10, 1, 0 },	/* SCC */
	{ 0xffa200, 0xffa2ff, 1,  3, 0, 0 },	/* DSP host port */
	{ 0xfffa00, 0xfffa3f, 2, 10, 1, 3, 16 },	/* MFP */
	{ 0xfffc00, 0xfffc3f, 2, 12, 1, 3 },	/* ACIAs */
};

static const struct dev *device(uaecptr addr)
{
	uae_u32 a = addr & 0x00ffffff;
	unsigned i;

	if (!falcon) {
		switch (ce_banktype[addr >> 16]) {
		case CE_MEMBANK_FAST32: return &dev_fast;
		case CE_MEMBANK_CHIP32: return &dev_ram32;
		default: return &dev_io;
		}
	}
	if ((addr >> 24) != 0 && (addr >> 24) != 0xff)
		return &dev_fast;
	if (a < STRamEnd)
		return &dev_stram;
	if ((a >= 0xe00000 && a < 0xf00000) || (a >= 0xfa0000 && a < 0xfc0000))
		return &dev_rom;
	if (a >= 0xff8000) {
		for (i = 0; i < sizeof devs / sizeof devs[0]; i++)
			if (a >= devs[i].lo && a <= devs[i].hi)
				return &devs[i];
	}
	return &dev_io;
}

static inline int bus_cycles(int port, uaecptr addr, int size)
{
	if (port == 1)
		return size;
	return ((int)(addr & (port - 1)) + size + port - 1) / port;
}

/* The dead clocks between two operations, by what the last one was and what the
 * next one is: AS stays high for more than the one clock every cycle has.  A
 * logic analyzer on a Falcon's bus shows one between two of a kind and between
 * a read and a write, none behind a write and none between data and a fetch
 * from the ROM; if the fetch is from the ST-RAM too, FALCREF's rows with the
 * caches off need one (there the analyzer cannot tell a fetch from data).
 * A read that goes on in the next long word asks for that a clock later, as
 * the data cache does (move.l $FF8282 has it in the analyzer's trace,
 * move.l $FF9800 takes none on three Falcons), if the cache is on: with it off
 * f030probe finds move.l at 2 mod 4 as fast as at 0.  A write does not. */
enum buskind { B_FETCH, B_READ, B_WRITE };
#define GAP_RAM		2	/* one, between two ST-RAM operations */
static const uae_u8 bus_gaps[3][3] = {
	/*	       fetch     read    write */
	/* fetch */ {       1, GAP_RAM, GAP_RAM },
	/* read  */ { GAP_RAM,       1,       1 },
	/* write */ {       0,       0,       1 },
};

static inline int bus_gap(const struct dev *d, int kind)
{
	int gap = d->gap && bus.gap ? bus_gaps[bus.kind][kind] : 0;

	return gap == GAP_RAM ? d == &dev_stram && bus.ram : gap;
}

/* When a bus cycle that begins at t ends. */
static evt_t device_end(evt_t t, int clocks, int grid, int turn)
{
	t += clocks;
	if (grid)
		t = (t + grid) & ~(evt_t)grid;
	if (turn) {
		if (t < bus.device + turn && t > bus.device)
			t = bus.device + turn;
		bus.device = t;
	}
	return t;
}

struct busop { evt_t start, ready, end; };

/* Run one operand's bus cycles, asked for at 'ask'.  part: it goes on with the
 * operand before it, no dead clock between.  words: the operand is there after
 * that many bus cycles (0: all). */
static void bus_run(int kind, uaecptr addr, int size, evt_t ask, bool part, int words, struct busop *o)
{
	const struct dev *d = device(addr);
	int n = bus_cycles(d->port, addr, size), i;
	evt_t t;

	/* The Blitter gives the bus back at the CPU's first access, and the
	 * clocks the CPU ran beside it with it */
	if (Blitter_CPU030_ParallelCycles) {
		evt_t save = currcycle, before;

		clock_set(ask);
		before = currcycle;
		Blitter_CPU030_BusAccess();
		if (currcycle != before) {
			evt_t back = (currcycle - before) / cpucycleunit;

			shift(back);
			ask += back;
			save += back * cpucycleunit;
		}
		currcycle = save > 0 ? save : 0;
	}
	if (Blitter_CPU030_CountBus)
		Blitter_CPU030_BusCount(n);

	bus.before = bus.free;
	t = later(ask, bus.free + (part ? 0 : bus_gap(d, kind)));
	o->ready = 0;
	for (i = 0; i < n; i++) {
		if (d == &dev_stram)
			t = ram_wait(t);
		if (i == 0)
			o->start = t;
		else if (kind == B_READ && d->gap && (regs.cacr & 0x100) && !(((addr & ~1) + 2 * i) & 3))
			t++;
		if (nCpuFreqShift)
			t = device_end(t, d->clocks, d->grid, d->turn);
		else
			t = device_end(t, d->clocks > 4 ? (d->clocks + 3) / 2 : d->clocks, d->grid / 2, d->turn / 2);
		if (d == &dev_stram)
			ram.busy = t;
		if (i + 1 == words)
			o->ready = t;
	}
	o->end = t;
	if (!o->ready)
		o->ready = t;
	bus.free = t;
	bus.gap = d->gap;
	bus.kind = kind;
	bus.ram = d == &dev_stram;
	if (trace_on && trace_opcode == 0x20000 && trace_left > 0)
		fprintf(stderr, "cpu030t   %s %08x.%d %lld..%lld\n", kind == B_FETCH ? "fetch" : kind == B_READ ? "read" : "write",
			kind == B_FETCH ? ipipe.pend[0].addr : addr, size, (long long)o->start, (long long)o->end);
}

uae_u64 cpu030t_bus_free(void)
{
	return (uae_u64)bus.free;
}

int cpu030t_ds_age(void)
{
	evt_t age = clock_now() - bus.before;

	return cpu030t_enabled && falcon && cpu030t_in_access && age > 0 && age < 100000000 ? (int)age : 0;
}

/* The access itself.  Devices see it on its last clock. */
static uae_u32 access_read(uaecptr addr, int size, evt_t end)
{
	const struct dev *d = device(addr);
	uae_u32 v;
	evt_t before;

	if (d == &dev_stram || d == &dev_rom || d == &dev_fast) {
		if (size == 1)
			return get_byte(addr);
		if (size == 2)
			return (addr & 1) ? (get_byte(addr) << 8) | get_byte(addr + 1) : get_word(addr);
		if (addr & 1)
			return (get_byte(addr) << 24) | (get_word(addr + 1) << 8) | get_byte(addr + 3);
		if (addr & 2)
			return (get_word(addr) << 16) | get_word(addr + 2);
		return get_long(addr);
	}
	clock_set(end - 1);
	before = clock_now();
	cpu030t_in_access = true;
	v = size == 4 ? get_long(addr) : size == 2 ? get_word(addr) : get_byte(addr);
	cpu030t_in_access = false;
	if (clock_now() != before)
		shift(clock_now() - before);
	return v;
}

static void access_write(uaecptr addr, int size, uae_u32 v, evt_t end)
{
	const struct dev *d = device(addr);
	evt_t before;

	if (d == &dev_stram || d == &dev_rom || d == &dev_fast) {
		if (size == 1) {
			put_byte(addr, v);
		} else if (size == 2) {
			if (addr & 1) {
				put_byte(addr, v >> 8);
				put_byte(addr + 1, v);
			} else {
				put_word(addr, v);
			}
		} else if (addr & 1) {
			put_byte(addr, v >> 24);
			put_word(addr + 1, v >> 8);
			put_byte(addr + 3, v);
		} else if (addr & 2) {
			put_word(addr, v >> 16);
			put_word(addr + 2, v);
		} else {
			put_long(addr, v);
		}
		return;
	}
	clock_set(end - 1);
	before = clock_now();
	cpu030t_in_access = true;
	if (size == 4)
		put_long(addr, v);
	else if (size == 2)
		put_word(addr, v);
	else
		put_byte(addr, v);
	cpu030t_in_access = false;
	if (clock_now() != before)
		shift(clock_now() - before);
}

/* ---- the instruction pipe ---- */

static bool itag_hit(uaecptr addr)
{
	int i = (addr >> 4) & 15;

	return (regs.cacr & 1) && (itags[i].valid & (1 << ((addr >> 2) & 3)))
		&& itags[i].tag == ((addr & ~0xffu) | regs.s);
}

static void itag_fill(uaecptr addr)
{
	int i = (addr >> 4) & 15;
	uae_u32 tag = (addr & ~0xffu) | regs.s;

	if ((regs.cacr & 3) != 1 || !ipipe.cachable)
		return;
	if (itags[i].tag != tag)
		itags[i].valid = 0;
	itags[i].tag = tag;
	itags[i].valid |= 1 << ((addr >> 2) & 3);
}

void cpu030t_icache_flush(int entry)
{
	if (entry < 0)
		memset(itags, 0, sizeof itags);
	else
		itags[(entry >> 2) & 15].valid &= ~(1 << (entry & 3));
}

/* The fetch that waited longest goes on the bus. */
static void pipe_fetch(void)
{
	uaecptr addr = ipipe.pend[0].addr;
	bool fast = device(ipipe.from) == &dev_fast;
	struct busop o;
	int i;

	/* (the address only selects the device: the MMU may have moved it) */
	bus_run(B_FETCH, ipipe.from & ~3, 4, ipipe.pend[0].ask, false, 0, &o);
	ipipe.pending--;
	memmove(&ipipe.pend[0], &ipipe.pend[1], ipipe.pending * sizeof ipipe.pend[0]);
	i = ipipe.nready++ & 3;
	ipipe.ready[i].addr = addr;
	ipipe.ready[i].at = o.end;
	ipipe.last_ready = o.end;
	if (fast && (regs.cacr & 0x13) == 0x11 && ipipe.cachable && !itags[(addr >> 4) & 15].valid) {
		for (i = 0; i < 4; i++)
			itag_fill((addr & ~15) + i * 4);
		bus.free += 3 * (CPU020_MEM_CYCLE - 1);
	}
	itag_fill(addr);
}

/* The fetches asked for before that clock go before a data access. */
static void pipe_before(evt_t ask)
{
	while (ipipe.pending && ipipe.pend[0].ask < ask)
		pipe_fetch();
}

/* Three words from pc on are wanted. */
static void pipe_want(uaecptr pc, int bytes, evt_t ask)
{
	uaecptr a = pc & ~3, last = (pc + bytes - 2) & ~3;

	if ((uae_s32)(ipipe.high + 4 - a) > 0)
		a = ipipe.high + 4;
	for (; (uae_s32)(last - a) >= 0; a += 4) {
		if (!itag_hit(a) && ipipe.pending < PIPE_PENDING) {
			ipipe.pend[ipipe.pending].addr = a;
			ipipe.pend[ipipe.pending++].ask = ask;
		}
		ipipe.high = a;
	}
}

/* The clock at which the word at addr is in the pipe. */
static evt_t pipe_need(uaecptr addr)
{
	int i;

	addr &= ~3;
	for (i = 0; i < ipipe.pending; i++) {
		if (ipipe.pend[i].addr == addr) {
			while (i-- >= 0)
				pipe_fetch();
			break;
		}
	}
	for (i = 0; i < 4; i++)
		if (ipipe.ready[i].addr == addr)
			return ipipe.ready[i].at;
	return 0;
}

/* The next instruction is elsewhere, known at t. */
static void pipe_branch(uaecptr pc, evt_t t)
{
	while (ipipe.pending && later(ipipe.pend[0].ask, bus.free + bus_gap(device(ipipe.from), B_FETCH)) < t)
		pipe_fetch();
	ipipe.pending = 0;
	memset(ipipe.ready, 0xff, sizeof ipipe.ready);
	ipipe.high = (pc & ~3) - 4;
	ipipe.last_ready = 0;
	pipe_want(pc, 4, t);
	ipipe.ask = t;		/* its third word: cpu030t_instruction_begin() */
	ipipe.target = pc;
}

/* ---- the execution unit ---- */

/* Start the instruction.  hit: its first operand is in the data cache. */
static void place(bool hit)
{
	const struct t030 *t = in.t;
	int ea_h = t->ea_h, ea_t = t->ea_t, ea_c = t->ea_c, op_h = t->op_h, op_c = in.op_c;
	int head, clocks;

	if (t->kind == K_RTS) {
		/* the return address from the data cache needs no bus: the
		 * write before it (JSR's push) finishes beside it */
		op_h = hit ? 7 : 1;
		op_c = 8;
	} else if (t->kind == K_RTE) {
		op_h = 1;
		op_c = 18;
	} else if (t->kind == K_MOVEMR || t->kind == K_MOVEMW) {
		op_c = 8;
	}
	if (hit && t->ea_read && ea_t > 0) {
		ea_c--;
		ea_t = 0;
		if (ea_h > 0)
			ea_h++;
	}
	head = ea_c ? ea_h : op_h;
	/* an effective address that is all head, without a read, goes on into
	 * the operation's head */
	if (ea_c && (t->head_add || (!t->ea_read && ea_h >= ea_c)))
		head += op_h;
	clocks = ea_c + op_c - (op_h < ea_t ? op_h : ea_t);
	in.start = exec.free;
	if (head < clocks)
		in.start = later(in.start, exec.end - head);
	if (in.need_all)
		in.start = later(in.start, in.need_all + (t->ea_read ? (in.length > 2 ? -1 : 1) : in.length > 2 ? 1 : 3));
	in.ea_end = in.start + ea_c;
	in.ea_t = ea_t;
	in.cur = in.ea_end + (t->kind == K_MOVEMR ? 4 : 2);
	in.placed = true;
}

/* The nominal end from what is known of the reads. */
static evt_t nominal_end(void)
{
	switch (in.t->kind) {
	case K_MOVEMR: return in.cur + 4;
	case K_MOVEMW: return in.ea_end + in.t->op_c;
	case K_RTS: return in.cur + 5;
	case K_RTE: return in.cur + 8;
	default: {
		int tail = in.ea_t + in.ea_wait;

		return in.ea_end - (in.t->op_h < tail ? in.t->op_h : tail) + in.op_c + in.op_wait;
	}
	}
}

/* How far the execution unit has come. */
static evt_t position(void)
{
	if (!in.placed)
		return later(exec.free, in.need_all);
	if (in.writes)
		return in.op_end;
	return in.reads ? later(in.ea_end, in.cur - 2) : in.start;
}

static bool ea_operand(void)
{
	return in.t->ea_read && in.reads == 0;
}

/* When the unit asks for a read; a hit has its data two clocks later. */
static evt_t read_ask(bool hit)
{
	evt_t ask;

	if (!in.placed)
		place(hit);
	if (ea_operand())
		ask = in.ea_end - 2;
	else
		ask = (in.writes ? later(in.cur, in.op_end) : in.cur) + (in.t->kind == K_MOVEMR ? 2 : 0);
	ask += walk.extra;
	return ask;
}

static void read_done(evt_t ask, evt_t ready, bool part, bool bus)
{
	if (part) {
		if (in.reads == 1 && in.t->ea_read) {
			in.ea_wait += (int)(ready - in.ea_end);
			in.ea_end = ready;
		} else {
			in.op_wait += (int)(ready - in.cur);
			in.cur = ready;
		}
		return;
	}
	if (ea_operand()) {
		if (ready > in.ea_end) {
			in.ea_wait = (int)(ready - in.ea_end);
			in.ea_end = ready;
		}
	} else {
		in.op_wait += (int)(ready - (ask - walk.extra) - 2);
		in.cur = ready;
		if (in.t->kind == K_MOVEMR && bus)	/* (back to back) */
			in.cur--;
	}
	walk.extra = 0;
	in.reads++;
}

/* ---- the core's accesses ---- */

/* Outside a modelled instruction: one after the other, from currcycle on. */
static uae_u32 plain_access(uaecptr addr, int size, bool write, uae_u32 v, bool part)
{
	evt_t from = currcycle;
	struct busop o;

	bus_run(write ? B_WRITE : B_READ, addr, size, clock_now(), part, 0, &o);
	ex.bus += o.end - clock_now();
	regs.ce020startcycle = from;
	if (write) {
		access_write(addr, size, v, o.end);
	} else {
		v = access_read(addr, size, o.end);
		ex.reads++;
	}
	clock_set(bus.free);
	regs.ce020endcycle = currcycle;
	return v;
}

static uae_u32 walk_access(uaecptr addr, int size, bool write, uae_u32 v)
{
	struct busop o;

	bus_run(write ? B_WRITE : B_READ, addr, size, position() + walk.extra, false, 0, &o);
	walk.extra = o.end - position();
	if (write)
		access_write(addr, size, v, o.end);
	else
		v = access_read(addr, size, o.end);
	return v;
}

uae_u32 cpu030t_read(uaecptr addr, int size)
{
	bool part = cpu030t_split > 1;
	struct busop o;
	uae_u32 v;
	evt_t ask, start;
	int words = 0;

	if (walk.on && cpu030t_placing)
		return walk_access(addr, size, false, 0);
	if (cpu030t_split)
		cpu030t_split = 2;
	if (!cpu030t_placing)
		return plain_access(addr, size, false, 0, part);

	ask = part ? bus.free : read_ask(false);
	if (operand.on) {
		if (size == 4 && !(addr & 3) && !(operand.size == 4 && !(operand.addr & 3))) {
			/* a long word of the cache: the bus cycle with the
			 * operand's address comes first */
			int from = operand.addr & 3, to = from + operand.size;

			if (((addr ^ operand.addr) & 4) != 0 && to > 4) {
				from = 0;
				to -= 4;
			} else if (to > 4) {
				to = 4;
			}
			words = ((to - 1) >> 1) - (from >> 1) + 1;
		}
		/* (the MMU has translated addr, not operand.addr: only the
		 * bits within its smallest page compare) */
		operand.second = (regs.cacr & 0x100) && ((addr ^ operand.addr) & 0xfc) != 0;
		if (operand.second) {
			/* the cache looks up the second long word a clock
			 * later, and so does the bus */
			ask = (operand.accesses ? bus.free : ask) + 1;
			if (!operand.accesses && fill.addr == (operand.addr & ~3u))
				ask = later(ask, fill.end + 2);
			part = operand.accesses > 0;
		}
		operand.accesses++;
	}
	if (regs.cacr & 0x100)
		dtags[(addr >> 4) & 15] = addr >> 4;
	start = in.start;
	if (!part)
		pipe_before(ask);
	bus_run(B_READ, addr, size, ask, part, words, &o);
	ask += in.start - start;	/* (the Blitter's shift) */
	in.last = o.end;
	if (words) {
		fill.addr = (operand.addr & ~3u) + (operand.second ? 4 : 0);
		fill.end = o.end;
	}
	read_done(ask, o.ready, part, true);
	v = access_read(addr, size, o.end);
	in.value = v;
	return v;
}

void cpu030t_write(uaecptr addr, int size, uae_u32 v)
{
	bool part = cpu030t_split > 1;
	struct busop o;
	evt_t ask;

	if (walk.on && cpu030t_placing) {
		walk_access(addr, size, true, v);
		return;
	}
	if (cpu030t_split)
		cpu030t_split = 2;
	if (!cpu030t_placing) {
		plain_access(addr, size, true, v, part);
		return;
	}
	if (!in.placed)
		place(false);
	if (part) {
		ask = bus.free;
	} else if (in.writes == 0) {
		in.op_end = nominal_end();
		ask = in.op_end - 2 + walk.extra;
	} else {
		ask = in.op_end + walk.extra;
	}
	if (!part && in.writes == 0)
		pipe_before(ask);
	bus_run(B_WRITE, addr, size, ask, part || in.writes > 0, 0, &o);
	if (regs.cacr & 0x100) {
		uae_u32 line = addr >> 4, last = (addr + size - 1) >> 4;

		/* The second line of the data cache takes a clock if its tag
		 * is another's: a long write to 14 mod 16 on the way through
		 * the memory (FALCREF's "RAM write buf+2"), but not one to the
		 * same address again and again (f030probe's run c) */
		if (last != line && dtags[last & 15] != last)
			bus.free++;
		if (regs.cacr & 0x2000)
			dtags[line & 15] = line, dtags[last & 15] = last;
	}
	if (!part) {
		walk.extra = 0;
		in.op_end = in.writes ? o.start + 2 : later(in.op_end, o.start + 2);
		in.writes++;
	}
	in.last = o.end;
	access_write(addr, size, v, o.end);
}

/* The core fetches ahead without taking time; what a fetch costs is decided
 * by the pipe above. */
uae_u32 cpu030t_fetch(uaecptr addr, int size)
{
	ipipe.from = addr;
	ipipe.cachable = currprefs.mmu_model ? (mmu030_cache_state & CACHE_ENABLE_INS) != 0
		: (ce_cachable[addr >> 16] & CACHE_ENABLE_INS) != 0;
	return size == 4 ? get_longi(addr) : get_wordi(addr);
}

void cpu030t_operand(uaecptr addr, int size)
{
	operand.on = cpu030t_placing;
	operand.addr = addr;
	operand.size = size;
	operand.accesses = 0;
	operand.second = false;
}

void cpu030t_operand_done(uae_u32 v)
{
	if (!operand.on)
		return;
	operand.on = false;
	in.value = v;
	if ((operand.addr & 3) + operand.size > 4 && (regs.cacr & 0x100)) {
		/* two long words of the cache: one clock more */
		if (!in.placed)
			place(operand.accesses == 0);
		if (operand.accesses == 0)
			in.cur++, in.ea_end++;
		else if (!operand.second) {
			if (in.t->ea_read && in.reads <= 1)
				in.ea_end++;
			else
				in.cur++;
		}
	}
	if (operand.accesses == 0) {
		evt_t ask = read_ask(true);

		read_done(ask, ask + (in.t->kind == K_RTS || in.t->kind == K_RTE ? 1 : 2), false, false);
	}
}

void cpu030t_burst(int clocks)
{
	if (cpu030t_placing) {
		bus.free += clocks;
		in.last = bus.free;
	} else {
		x_do_cycles(clocks * cpucycleunit);
	}
}

void cpu030t_walk(int clocks)
{
	if (cpu030t_placing) {
		walk.on = true;
		walk.extra += clocks;
	} else if (clocks) {
		x_do_cycles(clocks * cpucycleunit);
	}
}

void cpu030t_walk_end(void)
{
	walk.on = false;
}

/* ---- instructions ---- */

static void reset_to(evt_t t)
{
	exec.free = exec.end = t;
	if (bus.free > t)
		bus.free = t;
	pipe_branch(m68k_getpc(), t);
	ipipe.next = m68k_getpc();
	ipipe.ask = t;
}

void cpu030t_instruction_begin(uae_u16 opcode, uaecptr pc, int length)
{
	const struct t030 *t = &model[opcode];
	evt_t now = CyclesGlobalClockCounter;

	if (now != exec.free) {
		evt_t d = now - exec.free;

		if (d > 1000000 || d < -1000000) {	/* the start, or a snapshot */
			bus.free = now;
			reset_to(now);
			ram_resync(now);
		} else {
			shift(d);
		}
	}
	ex.done = false;
	if (regs.stopped) {		/* STOP once more: the core's four clocks, then it looks for an interrupt again */
		cpu030t_placing = false;
		return;
	}
	if (length < 2)
		length = 2;
	if (pc != ipipe.next)
		pipe_branch(pc, exec.free);
	/* A Bcc of one word asks for the word behind it only, and so does an RTS
	 * that was jumped to (behind other code its third word is on its way
	 * before it is decoded).  Is the word behind a Bcc the first of a long
	 * word the cache has, it comes to ask for the next one before it is
	 * decided.  (FALCREF's DSP loops, where such a fetch throws a line of
	 * the loop out of the cache, and its "RTS at" rows) */
	if (length != 2 || (t->kind != K_BCC && (t->kind != K_RTS || pc != ipipe.target)))
		pipe_want(pc, 6, ipipe.ask);
	else if (t->kind == K_BCC && (pc & 2) && itag_hit(pc + 2))
		pipe_want(pc, 8, ipipe.ask);
	else
		pipe_want(pc, 4, ipipe.ask);
	ipipe.target = 1;

	walk.on = false;
	walk.extra = 0;
	operand.on = false;
	cpu030t_split = 0;
	cpu030t_in_access = false;

	in.need = in.need_all = 0;
	if (ipipe.pending || ipipe.last_ready + 3 > exec.free || length > 6) {
		uaecptr a;

		if (length > 6)
			pipe_want(pc, length, exec.free);
		in.need = pipe_need(pc);
		in.need_all = in.need;
		/* its words, and for a one-word instruction the word behind it */
		for (a = (pc & ~3) + 4; (uae_s32)(pc + (length > 2 ? length : 4) - a) > 0; a += 4)
			in.need_all = later(in.need_all, pipe_need(a));
	}
	in.t = t;
	in.pc = pc;
	in.length = length;
	if (t->kind == K_NONE) {
		cpu030t_placing = false;
		/* It waits for the write before it, but an MMU instruction does
		 * not (f030probe's mmu.own.flt.*.base: a PFLUSH behind one) */
		clock_set(later((opcode & 0xffc0) == 0xf000 ? exec.free : later(exec.free, exec.end),
				in.need_all ? in.need_all + 1 : 0));
		return;
	}
	in.placed = false;
	in.ea_wait = in.op_wait = 0;
	in.op_c = t->op_c;
	in.reads = in.writes = 0;
	in.last = 0;
	switch (t->kind) {
	case K_JSR:
		/* a stack that is not on a long word: three clocks more
		 * (FALCREF's "stack slot" rows; pea has no such penalty) */
		if (m68k_areg(regs, 7) & 2)
			in.op_c += 3;
		break;
	case K_DIVL:
		if (regs.prefetch020[0] & 0x800)
			in.op_c = 90;
		break;
	case K_DIVUW: case K_DIVSW:
		in.dividend = m68k_dreg(regs, (opcode >> 9) & 7);
		in.value = m68k_dreg(regs, opcode & 7);
		break;
	default:
		break;
	}
	cpu030t_placing = true;
}

/* A division whose quotient does not fit is given up early when the high
 * word alone shows it, a little early when only the sign bit is lost. */
static void division_overflow(void)
{
	if (in.t->kind == K_DIVUW) {
		in.op_c = 6;
	} else {
		uae_s32 n = (uae_s32)in.dividend;
		uae_s32 d = (uae_s16)in.value;
		uae_u32 un = n < 0 ? 0u - (uae_u32)n : (uae_u32)n;
		uae_u32 ud = d < 0 ? 0u - (uae_u32)d : (uae_u32)d;

		if (un >> 16 >= ud)
			in.op_c = 12;
		else
			in.op_c = n < 0 ? 52 : 50;
	}
}

void cpu030t_instruction_end(uae_u16 opcode, uaecptr pc)
{
	const struct t030 *t = &model[opcode];
	uaecptr next = m68k_getpc();
	bool taken = t->flow;
	evt_t from = exec.free, end;

	if (ex.done) {			/* it ended in an exception, all is set */
		ex.done = false;
		return;
	}
	if (!cpu030t_placing) {
		exec.free = clock_now();
		exec.end = (opcode & 0xffc0) == 0xf000 ? later(exec.end, exec.free) : exec.free;
		if (next - pc >= 2 && next - pc <= 22) {
			ipipe.ask = exec.free - 3;
			ipipe.next = next;
		} else {
			reset_to(exec.free);
		}
		return;
	}
	cpu030t_placing = false;
	switch (t->kind) {
	case K_BCC:
	case K_DBCC: {
		int clocks;

		if (t->kind == K_BCC) {
			int len = (opcode & 0xff) == 0 ? 4 : (opcode & 0xff) == 0xff ? 6 : 2;

			taken = (opcode & 0xfe00) == 0x6000 || next != pc + len;
			clocks = taken || len > 2 ? 6 : 4;
		} else {
			taken = next != pc + 4;
			clocks = !taken && (m68k_dreg(regs, opcode & 7) & 0xffff) == 0xffff ? 10 : 6;
		}
		/* all head: it runs in the tail of what came before.  The
		 * displacement word is worked on for three clocks. */
		in.start = later(exec.free, (in.length > 2 ? in.need : in.need_all) + 3);
		end = in.start + clocks;
		if (in.length > 2)
			end = later(end, in.need_all + 3);
		in.placed = true;
		break;
	}
	default:
		if (!in.placed)
			place(false);
		if ((t->kind == K_DIVUW || t->kind == K_DIVSW) && GET_VFLG())
			division_overflow();
		end = in.writes ? in.op_end : nominal_end();
		break;
	}
	end += walk.extra;
	walk.extra = 0;
	exec.end = later(later(exec.end, end), in.last);
	exec.free = end - t->op_t;
	if (exec.free < (evt_t)CyclesGlobalClockCounter)	/* (a Blitter pass in a posted write) */
		exec.free = CyclesGlobalClockCounter;
	if (taken)
		pipe_branch(next, t->kind == K_BCC && in.length == 2 ? exec.free - 3 : exec.free);
	else if (t->kind == K_BCC || t->kind == K_DBCC)
		ipipe.ask = exec.free + (in.length > 2 ? 3 : 2);
	else
		ipipe.ask = exec.free - 3;
	ipipe.next = next;
	clock_set(exec.free);

	if (trace_on && trace_left > 0 && (opcode == trace_opcode || trace_opcode == 0x20000) && (trace_run || pc < 0x00e00000)) {
		if (trace_run && trace_opcode != 0x20000) {
			if (trace_skip-- > 0)
				return;
			trace_opcode = 0x20000;
		}
		trace_left--;
		fprintf(stderr, "cpu030t %04x pc=%08x at %lld start +%d free +%d end +%d bus +%d need +%d reads %d writes %d\n",
			opcode, pc, (long long)from, (int)(in.start - from), (int)(exec.free - from),
			(int)(exec.end - from), (int)(bus.free - from), in.need_all ? (int)(in.need_all - from) : 0,
			in.reads, in.writes);
	}
}

/* An instruction a fault cut short: it counts up to where it was, and nothing
 * overlaps across it. */
void cpu030t_abort(void)
{
	if (cpu030t_placing)
		clock_set(position() + walk.extra);
	cpu030t_placing = false;
	cpu030t_in_access = false;
	cpu030t_split = 0;
	walk.on = false;
	walk.extra = 0;
	operand.on = false;
	exec.free = exec.end = clock_now();
}

/* ---- exceptions ---- */

/* The clocks beside the accesses, fitted to f030probe section 2 (five runs,
 * each Falcon's own program at its own load address).  The manual's times
 * (MC68030UM 11.6.16-11.6.18) less two clocks an access have 18 for CHK, 8 for
 * TRAP #n, ILLEGAL and line A, and no zero divide; its 10 for TRAPV, TRAPcc and
 * trace is used as it is.  Interrupts: cpu030t_iack().
 * HATARI_F030_EXC=a,b,c,d,e,f refits ex_mfp (the acknowledge cycle), ex_div0,
 * ex_trap, ex_chk, ex_illegal and ex_linea. */
static int ex_mfp = 19, ex_div0 = 17, ex_trap = 9, ex_chk = 19, ex_illegal = 6, ex_linea = 5;

void cpu030t_exception_begin(int nr)
{
	if (cpu030t_placing)
		clock_set(position() + walk.extra);
	cpu030t_placing = false;
	cpu030t_in_access = false;
	cpu030t_split = 0;
	walk.on = false;
	walk.extra = 0;
	operand.on = false;
	ex.start = clock_now();
	ex.bus = 0;
	ex.reads = 0;
}

/* An interrupt's way to the first write of its stack frame, as a logic analyzer
 * shows it on a Falcon's bus (520 interrupts at 16 and 8 MHz): no cycle for five
 * clocks, then the acknowledge.  The MFP answers it after 19 clocks, on its
 * clock's grid (11 of the CPU's at 8 MHz), and two clocks later the frame
 * begins; an autovector's takes three clocks and the frame begins 13 later.
 * (The DSP and the SCC send vectors too; nobody has measured theirs.) */
void cpu030t_iack(int nr, bool mfp)
{
	evt_t t = later(ex.start, bus.free) + 5;

	if (mfp) {
		t = nCpuFreqShift ? device_end(t, ex_mfp, 3, 0) : device_end(t, (ex_mfp + 3) / 2, 1, 0);
		bus.device = t;
		t += 2;
	} else {
		t += 3 + (nr == 26 || nr == 28 ? 13 : 2);
	}
	clock_set(later(t, CyclesGlobalClockCounter));
}

void cpu030t_exception_end(int nr)
{
	int clocks, others;

	if (nr == 2 || nr == 3) {
		/* bus and address errors: the bus time only.  The MMU's faults
		 * are fitted as they are (mmu030_faultb_clocks) */
		reset_to(clock_now());
		ex.done = true;
		return;
	}
	if (nr >= 24 && nr < 32)
		clocks = 0;				/* all is in the acknowledge */
	else if (nr >= 32 && nr < 48)
		clocks = ex_trap;
	else switch (nr) {
	case 4: clocks = ex_illegal; break;
	case 10: case 11: clocks = ex_linea; break;
	case 5: clocks = ex_div0; break;
	case 6: clocks = ex_chk; break;
	case 7: case 9: clocks = 10; break;
	default: clocks = 8; break;			/* privilege and the rest */
	}
	if (!ex.reads)
		clocks++;				/* the vector from the data cache */
	others = (int)(clock_now() - ex.start - ex.bus);
	if (trace_opcode == 0x10000 && trace_left > 0) {
		trace_left--;
		fprintf(stderr, "cpu030t exception %d internal %d bus %d other %d\n", nr, clocks, (int)ex.bus, others);
	}
	if (clocks > others)
		currcycle += (evt_t)(clocks - others) * cpucycleunit;
	reset_to(clock_now());
	ex.done = true;
}

/* ---- set-up ---- */

void cpu030t_init(void)
{
	const char *env = getenv("HATARI_CPU030_TIMING");
	bool asked;

	cpu030t_enabled = false;
	cpu030t_placing = false;
	cpu030t_in_access = false;
	falcon = Config_IsMachineFalcon();
	/* On by default on a Falcon; HATARI_CPU030_TIMING=off gives the bare
	 * cycle-exact core, =manual turns the model on for any 68030 machine */
	if (env && strcmp(env, "off") == 0)
		return;
	asked = env && strcmp(env, "manual") == 0;
	if (!asked && !falcon)
		return;
	if (currprefs.cpu_model != 68030 || !currprefs.cpu_cycle_exact) {
		if (asked)
			Log_Printf(LOG_WARN, "HATARI_CPU030_TIMING=manual needs a 68030 in cycle-exact mode; ignored\n");
		return;
	}
	env = getenv("HATARI_F030_EXC");
	if (env)
		sscanf(env, "%d,%d,%d,%d,%d,%d", &ex_mfp, &ex_div0, &ex_trap, &ex_chk, &ex_illegal, &ex_linea);
	env = getenv("HATARI_F030_STEAL");
	if (env)
		sscanf(env, "%d,%d,%d", &steal_refresh, &steal_sound, &refresh_period);
	if (!model)
		build_model();
	if (!model)
		return;
	env = getenv("HATARI_CPU030_TIMING_TRACE");
	trace_run = 0;
	trace_on = env && sscanf(env, "%x,%d,%d,%d", &trace_opcode, &trace_left, &trace_run, &trace_skip) >= 2;
	if (!trace_on)
		trace_opcode = -1;
	memset(itags, 0, sizeof itags);
	memset(&ipipe, 0, sizeof ipipe);
	memset(dtags, 0xff, sizeof dtags);
	ipipe.cachable = true;
	ipipe.next = 1;				/* (no instruction is there) */
	ram.busy = 0;
	exec.free = -2000000;			/* the first instruction sets the clocks */
	cpu030t_enabled = true;
	Log_Printf(LOG_INFO, "68030 timing: execution unit and bus on their own time lines (MC68030 User's Manual, %s bus); HATARI_CPU030_TIMING=off for the bare core\n",
		   falcon ? "Falcon030" : "generic");
}
