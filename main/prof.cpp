/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "prof.h"
#include "hwcfg.h"

#ifdef UART_CONTROL

#include <cstdio>
#include "driver/gptimer.h"
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "riscv/csr.h"

#define PROF_RATE 9973       // Hz, prime: no beat with frames or lines
#define PROF_MAX  (PROF_RATE * 30)

static gptimer_handle_t timers[2];
static uint32_t* samples[2];
static volatile uint32_t count[2];
static volatile bool running;

static bool IRAM_ATTR on_alarm(gptimer_handle_t, const gptimer_alarm_event_data_t*, void* ctx) {
  int core = (int) ctx;
  uint32_t n = count[core];
  if (running && n < PROF_MAX) {
    samples[core][n] = RV_READ_CSR(mepc);
    count[core] = n + 1;
  }
  return false;
}

static void init_core(void* arg) {
  int core = xPortGetCoreID();
  gptimer_config_t cfg = {};
  cfg.clk_src = GPTIMER_CLK_SRC_DEFAULT;
  cfg.direction = GPTIMER_COUNT_UP;
  cfg.resolution_hz = 10000000;
  cfg.intr_priority = 3;   // above the LCD interrupt, so that is sampled too
  ESP_ERROR_CHECK(gptimer_new_timer(&cfg, &timers[core]));
  gptimer_event_callbacks_t cbs = {};
  cbs.on_alarm = on_alarm;
  ESP_ERROR_CHECK(gptimer_register_event_callbacks(timers[core], &cbs, (void*) core));
  gptimer_alarm_config_t alarm = {};
  alarm.alarm_count = 10000000 / PROF_RATE;
  alarm.flags.auto_reload_on_alarm = true;
  ESP_ERROR_CHECK(gptimer_set_alarm_action(timers[core], &alarm));
  ESP_ERROR_CHECK(gptimer_enable(timers[core]));
  xTaskNotifyGive((TaskHandle_t) arg);
  vTaskDelete(NULL);
}

void prof_start() {
  for (int core = 0; core < 2; core++) {
    if (!samples[core])
      samples[core] = (uint32_t*) heap_caps_malloc(PROF_MAX * 4, MALLOC_CAP_SPIRAM);
    if (!timers[core]) {
      xTaskCreatePinnedToCore(init_core, "prof", 3072, xTaskGetCurrentTaskHandle(), 20, NULL, core);
      ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    }
    count[core] = 0;
  }
  running = true;
  for (int core = 0; core < 2; core++)
    gptimer_start(timers[core]);
}

void prof_stop_and_dump() {
  if (!running) {
    printf("#ERR not running\n");
    return;
  }
  for (int core = 0; core < 2; core++)
    gptimer_stop(timers[core]);
  running = false;
  for (int core = 0; core < 2; core++) {
    uint32_t size = count[core] * 4;
    printf("#DATA %lu %08lx\n", (unsigned long) size,
           (unsigned long) esp_rom_crc32_le(0, (uint8_t*) samples[core], size));
    fflush(stdout);
    uart_write_bytes(UART_NUM_0, samples[core], size);
    uart_wait_tx_done(UART_NUM_0, portMAX_DELAY);
    printf("\n");
  }
  printf("#OK\n");
}

#endif
