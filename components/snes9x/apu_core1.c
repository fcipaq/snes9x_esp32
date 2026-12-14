/* This file is part of Snes9x. See LICENSE file. */

/* SPC700 on core 1. See apu_core1.h for the synchronisation scheme. */

#include "snes9x.h"
#include "apu_core1.h"

#if APU_ON_CORE1 && !defined(USE_BLARGG_APU)

#include "apu.h"
#include "cpuexec.h"
#include "platform.h"
#include "render_core1.h"

/* max. SPC700 instructions per call of S9xAPUCore1Run, so core 1 can interleave audio mixing */
#define APU_SLICE 256

volatile uint32_t S9xAPUTarget;
uint32_t S9xCPULineBase;

static volatile uint32_t apu_now;     /* core 1: APU position on the shared timeline */
static uint32_t apu_line_base;        /* core 1: master cycles at the start of the APU's line */
static uint32_t apu_line_count;
static volatile bool pause_req = true; /* core 1 starts paused until S9xAPUCore1Resume() */
static volatile bool paused;
static volatile bool active;          /* core 1 is running the APU */

/* ---------------------------------------------------------------- core 0 */

void __not_in_flash_func(S9xAPUSync)(void)
{
   uint32_t now;

   if (!active)
      return;

   now = S9xCPUAbsTime();
   S9xAPUTarget = now;
   if ((int32_t) (apu_now - now) <= 0)
   {
      uint32_t t0 = time_us_32();
      while ((int32_t) (apu_now - now) <= 0)
      {
         /* core 1 normally catches up within microseconds */
         if (time_us_32() - t0 > 1000000)
            S9xAPUCore1Stalled();
         tight_loop_contents();
      }
   }
   __dmb();
}

void __attribute__((weak)) S9xAPUCore1Stalled(void)
{
}

void S9xAPUPortWriteDone(void)
{
   __dmb();
}

void S9xAPUCore1Pause(void)
{
   int32_t rel;

   if (!active)
      return;

   pause_req = true;
   while (!paused)
      tight_loop_contents();
   __dmb();
   active = false;

   /* express APU.Cycles relative to the CPU's line again, as the lockstep code and save states expect */
   rel = (int32_t) (apu_line_base + (uint32_t) APU.Cycles - S9xCPULineBase);
   APU.Cycles = rel;
   apu_line_base = S9xCPULineBase;

   /* what S9xMainLoop does at the end of each frame in lockstep mode (needed for save states) */
   IAPU.Registers.PC = IAPU.PC - IAPU.RAM;
   S9xAPUPackStatus();
}

void S9xAPUCore1Resume(void)
{
   if (active)
      return;

   /* APU.Cycles is relative to the CPU's current line (after a reset, state load, or pause) */
   apu_line_base = S9xCPULineBase;
   apu_now = apu_line_base + (uint32_t) APU.Cycles;
   S9xAPUTarget = S9xCPUAbsTime();
   __dmb();
   active = true;
   pause_req = false;
   while (paused)
      tight_loop_contents();
}

/* ---------------------------------------------------------------- core 1 */

bool S9xAPUCore1PollPause(void)
{
   if (!pause_req)
      return false;

   __dmb();
   paused = true;
   while (pause_req)
      tight_loop_contents();
   __dmb();
   paused = false;
   return true;
}

/* SPC700 timers, clocked once per scanline (was done in S9xDoHBlankProcessing in lockstep mode) */
static void apu_new_line(void)
{
   APU.Cycles -= Settings.H_Max;
   apu_line_base += Settings.H_Max;
   apu_line_count++;

   if (APU.TimerEnabled [2])
   {
      APU.Timer [2] += 4;
      while (APU.Timer [2] >= APU.TimerTarget [2])
      {
         IAPU.RAM [0xff] = (IAPU.RAM [0xff] + 1) & 0xf;
         APU.Timer [2] -= APU.TimerTarget [2];
         IAPU.WaitCounter++;
         IAPU.APUExecuting = true;
      }
   }
   if (apu_line_count & 1)
   {
      if (APU.TimerEnabled [0])
      {
         APU.Timer [0]++;
         if (APU.Timer [0] >= APU.TimerTarget [0])
         {
            IAPU.RAM [0xfd] = (IAPU.RAM [0xfd] + 1) & 0xf;
            APU.Timer [0] = 0;
            IAPU.WaitCounter++;
            IAPU.APUExecuting = true;
         }
      }
      if (APU.TimerEnabled [1])
      {
         APU.Timer [1]++;
         if (APU.Timer [1] >= APU.TimerTarget [1])
         {
            IAPU.RAM [0xfe] = (IAPU.RAM [0xfe] + 1) & 0xf;
            APU.Timer [1] = 0;
            IAPU.WaitCounter++;
            IAPU.APUExecuting = true;
         }
      }
   }
}

int __not_in_flash_func(S9xAPUCore1Run)(void)
{
   uint32_t target = S9xAPUTarget;
   int n = 0;

   while ((int32_t) (apu_line_base + (uint32_t) APU.Cycles - target) <= 0 && n < APU_SLICE)
   {
#if RENDER_ON_CORE1
      /* core 0 waits for its render job: hand over at once (the APU has nothing
       * to do anyway, emulation is stopped while the batch is drawn) */
      if (S9xRenderJobState == RENDER_JOB_POSTED)
         break;
#endif
      if (*(volatile bool*) &IAPU.APUExecuting)
      {
         APU_EXECUTE1();
      }
      else
      {
         /* SPC700 is idle (shutdown speed hack): jump to the CPU time, but stop at the
          * next line so the timers that wake it up are still clocked */
         int32_t rel = (int32_t) (target - apu_line_base) + 1;
         APU.Cycles = rel > (int32_t) Settings.H_Max ? (int32_t) Settings.H_Max : rel;
      }
      n++;

      if (APU.Cycles >= (int32_t) Settings.H_Max)
         apu_new_line();
   }

   __dmb();
   apu_now = apu_line_base + (uint32_t) APU.Cycles;
   return n;
}

#endif
