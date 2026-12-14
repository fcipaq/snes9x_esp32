/* This file is part of Snes9x. See LICENSE file. */

/*
 * Run the SPC700 on core 1, in parallel with the 65816 on core 0.
 *
 * Time base: both sides count master cycles on a shared, wrapping 32 bit
 * timeline: abs = line_base + Cycles. Core 0 publishes its current time in
 * S9xAPUTarget (once per 65816 instruction); core 1 runs the SPC700 until
 * it is just past that time and publishes its own position, so the APU
 * trails the CPU and never runs ahead of it - exactly the condition the
 * original lockstep loop "while (APU.Cycles <= CPU.Cycles)" enforced.
 *
 * Whenever core 0 touches the APU ports ($2140-$217F) it first waits until
 * the APU has caught up with the CPU (S9xAPUSync), so port reads and writes
 * see the same APU state as in lockstep mode. In between, both cores run
 * freely. The SPC700 timers ($FD-$FF) are clocked on core 1 as well.
 *
 * Enabled with the CMake option APU_ON_CORE1 (default ON).
 */
#ifndef _APU_CORE1_H_
#define _APU_CORE1_H_

#include <stdint.h>
#include <stdbool.h>

#if APU_ON_CORE1

extern volatile uint32_t S9xAPUTarget;   /* written by core 0 */
extern uint32_t S9xCPULineBase;          /* core 0: master cycles at the start of the current line */

#define S9xCPUAbsTime() (S9xCPULineBase + (uint32_t) CPU.Cycles)
#define S9xAPUPublishCPUTime() (S9xAPUTarget = S9xCPUAbsTime())

/* core 0 */
void S9xAPUSync(void);            /* wait until the APU has caught up with the CPU */
void S9xAPUPortWriteDone(void);   /* memory barrier after writing an APU port */
void S9xAPUCore1Stalled(void);    /* called when core 1 does not catch up for 1 s (weak, port may override) */
void S9xAPUCore1Pause(void);      /* stop core 1 from running the APU (menu, save states, reset) */
void S9xAPUCore1Resume(void);     /* (re)start it; also used for the first start */

/* core 1 */
bool S9xAPUCore1PollPause(void);  /* true if a pause was served */
int  S9xAPUCore1Run(void);        /* run the APU towards the CPU time; returns instructions executed */

#endif
#endif
