/* This file is part of Snes9x. See LICENSE file. */

/* Splitting a batch of lines between the two render cores. See render_core1.h. */

#include "snes9x.h"
#include "gfx.h"
#include "render_core1.h"

#if RENDER_ON_CORE1

#include <string.h>

#if defined(ESP_PLATFORM)
#include "platform.h"
#define RENDER_TIME_US() time_us_32()
#define RENDER_DMB()     __dmb()
#else
#include <time.h>
#ifndef __not_in_flash_func
#define __not_in_flash_func(x) x
#endif
static uint32_t RENDER_TIME_US(void)
{
   struct timespec ts;
   clock_gettime(CLOCK_MONOTONIC, &ts);
   return (uint32_t) (ts.tv_sec * 1000000u + ts.tv_nsec / 1000);
}
#define RENDER_DMB()     __sync_synchronize()
#endif

/* batches with fewer lines are not worth the hand-over */
#ifndef RENDER_SPLIT_MIN_LINES
#define RENDER_SPLIT_MIN_LINES 16
#endif
/* ... nor batches that take less than this on core 0 alone (estimated from the
 * measured time per line): the hand-over and core 1 starting with cold code
 * would cost more than they save. Many small batches come from games that change
 * PPU registers in the middle of the frame. */
#ifndef RENDER_SPLIT_MIN_US
#define RENDER_SPLIT_MIN_US 250
#endif
/* share of lines for core 1, in 1/256: start value and limits */
#define RENDER_SHARE_START 96
#define RENDER_SHARE_MIN   16
#define RENDER_SHARE_MAX   192

extern SGFX GFX1;

/* job hand-over: S9xRenderJobState with acquire/release ordering publishes
 * GFX1/job_* (core 0 -> core 1) and the rendered lines (core 1 -> core 0) */
volatile uint32_t S9xRenderJobState;
static uint32_t job_starty, job_endy;
static uint32_t job_time_us;

#define JOB_LOAD()      __atomic_load_n(&S9xRenderJobState, __ATOMIC_ACQUIRE)
#define JOB_STORE(v)    __atomic_store_n(&S9xRenderJobState, (v), __ATOMIC_RELEASE)

render_split_stats_t S9xRenderSplitStats = { 0, 0, 0, RENDER_SHARE_START, RENDER_SPLIT_MIN_US };

/* time per line on core 0, in 1/256 us (running average) */
static uint32_t line_time_c0 = 0;

#ifdef RENDER_SPLIT_TEST
/* host test only: fixed share, and core 1's part run right here (deterministic) */
int render_test_share = -1;
int render_test_serial = 0;
#endif

static bool claim(uint32_t new_state)
{
   uint32_t expected = RENDER_JOB_POSTED;
   return __atomic_compare_exchange_n(&S9xRenderJobState, &expected, new_state, false,
                                      __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}

/* ---------------------------------------------------------------- core 1 */

bool __not_in_flash_func(S9xRenderCore1Poll)(void)
{
   uint32_t t0;

   if (JOB_LOAD() != RENDER_JOB_POSTED || !claim(RENDER_JOB_CORE1))
      return false;

   t0 = RENDER_TIME_US();
   c1_S9xRenderLines(job_starty, job_endy);
   job_time_us = RENDER_TIME_US() - t0;
   JOB_STORE(RENDER_JOB_DONE);           /* release: all pixels written before DONE */
   return true;
}

/* ---------------------------------------------------------------- core 0 */

void __not_in_flash_func(S9xRenderLinesSplit)(uint32_t starty, uint32_t endy)
{
   uint32_t lines = endy - starty + 1;
   uint32_t lines1, split, t0, t_core0, t_core1, t_wall, est_single;

   if (starty > endy || lines < RENDER_SPLIT_MIN_LINES ||
       ((lines * line_time_c0) >> 8) < S9xRenderSplitStats.min_us)
   {
      S9xRenderSplitStats.single++;
      t0 = RENDER_TIME_US();
      S9xRenderLines(starty, endy);
      if (starty <= endy)
      {
         uint32_t c = ((RENDER_TIME_US() - t0) << 8) / lines;
         line_time_c0 += ((int32_t) c - (int32_t) line_time_c0) / 8;
      }
      return;
   }

#ifdef RENDER_SPLIT_TEST
   if (render_test_share >= 0)
      S9xRenderSplitStats.share = render_test_share;
#endif
   /* core 1 gets the bottom lines1 lines */
   lines1 = (lines * S9xRenderSplitStats.share + 128) >> 8;
   if (lines1 < 1)
      lines1 = 1;
   if (lines1 > lines - 1)
      lines1 = lines - 1;
   split = endy + 1 - lines1;

   /* hand over: core 1 renders with a copy of the render state */
   memcpy(&GFX1, &GFX, sizeof(SGFX));
   job_starty = split;
   job_endy = endy;
   JOB_STORE(RENDER_JOB_POSTED);         /* release: GFX1 and job_* visible to core 1 */
#ifdef RENDER_SPLIT_TEST
   if (render_test_serial)
      S9xRenderCore1Poll();
#endif

   t0 = RENDER_TIME_US();
   S9xRenderLines(starty, split - 1);
   t_core0 = RENDER_TIME_US() - t0;
   est_single = (lines * line_time_c0) >> 8;   /* what one core would have needed */

   if (claim(RENDER_JOB_CORE0))
   {
      /* core 1 did not start yet: render its part here */
      S9xRenderLines(split, endy);
      JOB_STORE(RENDER_JOB_IDLE);
      S9xRenderSplitStats.taken_back++;
      return;
   }

   while (JOB_LOAD() != RENDER_JOB_DONE)
      ;
   t_wall = RENDER_TIME_US() - t0;
   t_core1 = job_time_us;
   JOB_STORE(RENDER_JOB_IDLE);
   S9xRenderSplitStats.batches++;

   /* Did it pay? If the split batch took as long as one core would have, raise
    * the minimum batch time towards this batch; otherwise slowly lower it again. */
   if (est_single)
   {
      uint32_t min_us = S9xRenderSplitStats.min_us;
      if (t_wall >= est_single)
      {
         uint32_t target = est_single + est_single / 4;
         if (target > min_us)
            min_us += (target - min_us) / 4 + 1;
      }
      else if (min_us > RENDER_SPLIT_MIN_US)
         min_us -= (min_us >> 6) + 1;
      if (min_us < RENDER_SPLIT_MIN_US)
         min_us = RENDER_SPLIT_MIN_US;
      S9xRenderSplitStats.min_us = min_us;
   }

   /* balance: aim for equal finish times, from the time per line of each core */
   if (t_core0 > 20 && t_core1 > 20)
   {
      uint32_t c0 = (t_core0 << 8) / (lines - lines1);   /* time per line, 1/256 us */
      line_time_c0 += ((int32_t) c0 - (int32_t) line_time_c0) / 8;
      uint32_t c1 = (t_core1 << 8) / lines1;
      uint32_t ideal = (c0 << 8) / (c0 + c1);           /* share for core 1 */
      int32_t share = (int32_t) S9xRenderSplitStats.share;
      share += ((int32_t) ideal - share) / 8;
      if (share < RENDER_SHARE_MIN)
         share = RENDER_SHARE_MIN;
      if (share > RENDER_SHARE_MAX)
         share = RENDER_SHARE_MAX;
      S9xRenderSplitStats.share = share;
   }
}

#endif /* RENDER_ON_CORE1 */
