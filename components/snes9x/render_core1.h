/* This file is part of Snes9x. See LICENSE file. */

/*
 * Rendering on both cores.
 *
 * Every batch of lines that S9xUpdateScreen draws is split: core 0 renders the
 * upper part, core 1 the lower part, at the same time. Emulation is stopped
 * while a batch is drawn, so the PPU state does not change and no snapshots are
 * needed - the result is identical to rendering on one core.
 *
 * Core 1 runs a second copy of the renderer (render_core1.c compiles gfx.c and
 * tile.c again with its own render state GFX1/TBG1 and c1_ function names). The
 * shared data (PPU, VRAM, tile cache, line tables, frame buffer) is only read,
 * except the tile cache, whose slots are per colour depth (ppu.h) so both cores
 * can fill it at the same time.
 *
 * If core 1 does not pick up its part in time (it is busy or not running),
 * core 0 renders it itself, so this is never slower than one core and cannot
 * deadlock. The split adapts to the measured speed of both cores.
 *
 * CMake option RENDER_ON_CORE1 (default ON).
 */
#ifndef _RENDER_CORE1_H_
#define _RENDER_CORE1_H_

#include <stdint.h>
#include <stdbool.h>

#if RENDER_ON_CORE1

enum
{
   RENDER_JOB_IDLE = 0,
   RENDER_JOB_POSTED,
   RENDER_JOB_CORE1,     /* claimed by core 1 */
   RENDER_JOB_CORE0,     /* taken back by core 0 */
   RENDER_JOB_DONE
};

extern volatile uint32_t S9xRenderJobState;

/* core 0: render lines starty..endy on both cores */
void S9xRenderLinesSplit(uint32_t starty, uint32_t endy);

/* core 1: run a posted job; returns true if it did */
bool S9xRenderCore1Poll(void);

/* statistics (for the profiler / debugging) */
typedef struct
{
   uint32_t batches;     /* batches split between the cores */
   uint32_t single;      /* batches too small to split */
   uint32_t taken_back;  /* parts core 0 rendered itself because core 1 was late */
   uint32_t share;       /* current share of lines for core 1, in 1/256 */
   uint32_t min_us;      /* batches estimated below this (us on one core) are not split; adapts */
} render_split_stats_t;

extern render_split_stats_t S9xRenderSplitStats;

/* the core 1 copy of the renderer (render_core1.c) */
void c1_S9xRenderLines(uint32_t starty, uint32_t endy);

#endif
#endif
