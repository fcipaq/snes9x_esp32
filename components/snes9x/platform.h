/* SPDX-License-Identifier: GPL-2.0-or-later */
/* ESP32-P4 versions of the few platform functions the core uses. The core itself is kept
 * the same as in picoheld2_rp2350_snes9x, so fixes can be copied between the projects. */
#ifndef _SNES9X_PLATFORM_H_
#define _SNES9X_PLATFORM_H_

#include <stdint.h>
#include "esp_heap_caps.h"
#include "esp_timer.h"

/* The RP2350 version keeps hot code in internal RAM with this macro. */
#if SNES_CODE_IN_RAM
#define __not_in_flash_func(name) __attribute__((section(".iram1.snes9x." #name))) name
#else
#define __not_in_flash_func(name) name
#endif

#define __dmb()               __sync_synchronize()
#define tight_loop_contents() __asm__ volatile ("nop")

static inline uint32_t time_us_32(void)
{
   return (uint32_t) esp_timer_get_time();
}

/* big buffers: PSRAM */
#define sfe_mem_malloc(size)     heap_caps_malloc((size), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
#define sfe_mem_calloc(n, size)  heap_caps_calloc((n), (size), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
#define sfe_mem_free(p)          heap_caps_free(p)

#endif
