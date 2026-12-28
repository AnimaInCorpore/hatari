/*
 * MC68030 instruction and bus timing.
 *
 * The 68030 "cycle-exact" core (gencpu table 23) runs an instruction as a row
 * of bus accesses, one after the other.  A 68030 does not work like that: the
 * execution unit runs beside the bus controller, a write is posted, the next
 * instruction starts in the tail of the one before.  This file places what an
 * instruction does on two time lines, the execution unit's and the bus's, by
 * the head/tail rules of the MC68030 User's Manual (chapter 11), with bus
 * cycles as long as a Falcon030's are.
 *
 * On by default on a Falcon in cycle-exact mode, with and without --mmu.
 * HATARI_CPU030_TIMING=off gives the bare cycle-exact core, =manual turns the
 * model on for any 68030 machine (with generic bus cycles).
 */
#ifndef CPU030_TIMING_H
#define CPU030_TIMING_H

/* The model is in use: it alone decides when an access happens and how long
 * an instruction takes. */
extern bool cpu030t_enabled;

/* The running instruction is one the model knows: its instruction fetches,
 * its bus accesses and the core's own cycles add nothing to currcycle. */
extern bool cpu030t_placing;

/* The core is in the handler of a data access, with currcycle at the clock
 * the device sees it: wait states a handler asks for are already counted. */
extern bool cpu030t_in_access;

/* The MMU core sends a misaligned operand to the bus in parts (word + word,
 * byte + byte, byte + word + byte): 1 before the first part, 2 before a later
 * one, 0 outside.  The parts are one operand to the model, as in the core
 * without the MMU. */
extern int cpu030t_split;

void cpu030t_init(void);

/* One instruction: begin with currcycle = 0, end sets currcycle to what the
 * instruction took. */
void cpu030t_instruction_begin(uae_u16 opcode, uaecptr pc, int length);
void cpu030t_instruction_end(uae_u16 opcode, uaecptr pc);

/* The bus accesses. */
uae_u32 cpu030t_read(uaecptr addr, int size);
void cpu030t_write(uaecptr addr, int size, uae_u32 v);
uae_u32 cpu030t_fetch(uaecptr addr, int size);

/* An operand read through the data cache: between the two calls the bus sees
 * only the long words that missed. */
void cpu030t_operand(uaecptr addr, int size);
void cpu030t_operand_done(uae_u32 v);
void cpu030t_burst(int clocks);

/* The MMU's table search: its own clocks, then its accesses until walk_end. */
void cpu030t_walk(int clocks);
void cpu030t_walk_end(void);

/* CPU clocks from the end of the bus cycle before the running device access
 * to now, 0 if the model is not in use. */
int cpu030t_ds_age(void);
/* ... and for the Blitter, which shares the ST-RAM with refresh, Videl and DMA sound */
extern int cpu030t_blitter_wait(uae_u64 at, int clocks);
/* the sound DMA has just moved bytes that no fixed rate gives (channel 0 record, 1 play in handshake) */
extern void cpu030t_dma_moved(int channel, int bytes);
/* the clock at which the CPU's last bus operation is over */
extern uae_u64 cpu030t_bus_free(void);

void cpu030t_icache_flush(int entry);	/* a long word's index, or -1 for all */
void cpu030t_abort(void);
void cpu030t_exception_begin(int nr);
void cpu030t_iack(int nr, bool mfp);
void cpu030t_exception_end(int nr);

#endif
