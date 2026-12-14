/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "uart_ctrl.h"
#include "hwcfg.h"

__attribute__((weak)) bool uart_ctrl_app_command(const char*) { return false; }
__attribute__((weak)) void uart_ctrl_pause_emulation() {}
__attribute__((weak)) void uart_ctrl_resume_emulation() {}

#ifdef UART_CONTROL

#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ff.h"

#include <picoengine.h>
#include "emumgr.h"
#include "emumgr_hal.h"
extern "C" {
#include "lcd_drv.h"
}

namespace {
constexpr uart_port_t port = UART_NUM_0;
constexpr int key_frames = 4;

struct input_t { uint16_t mask; uint16_t frames; };
constexpr int queue_size = 256;
input_t queue[queue_size];
int queue_head = 0;
int queue_count = 0;
uint32_t pressed = 0;

char line[200];
int line_length = -1;  // -1: not inside a ':' command
int escape_state = 0;
bool last_was_cr = false;
bool ready = false;

void enqueue(uint32_t mask, int frames) {
  if (queue_count == queue_size) {
    printf("#ERR input queue full\n");
    return;
  }
  queue[(queue_head + queue_count++) % queue_size] = { (uint16_t) mask, (uint16_t) frames };
}

void enqueue_key(int button) {
  enqueue(1u << button, key_frames);
  enqueue(0, key_frames);
}

void help() {
  printf("#HELP wasd/arrows=move Enter/j=A b x y t=START e=SEL q=L r=R m=menu p=screenshot "
         ":in MASK FRAMES :ls [DIR] :rom PATH :save PATH :load PATH :get PATH :baud RATE :heap :reboot\n");
}

// One text line per row, run-length encoded: 4 hex digits RGB565 + 2 hex digits (run length - 1).
// A row equal to the previous one is sent as "=". Same format as the launcher's.
void screenshot() {
  const int width = lcd_get_fb_width();
  const int height = lcd_get_fb_height();
  const uint16_t *fb = lcd_get_fb();

  printf("#SHOT %d %d %08lx\n", width, height,
         (unsigned long) esp_rom_crc32_le(0, (const uint8_t *) fb, width * height * 2));
  for (int y = 0; y < height; y++) {
    const uint16_t *row = &fb[y * width];
    if (y && !memcmp(row, row - width, width * 2)) {
      printf("=\n");
      continue;
    }
    for (int x = 0; x < width;) {
      int run = 1;
      while (x + run < width && run < 256 && row[x + run] == row[x])
        run++;
      printf("%04x%02x", row[x], run - 1);
      x += run;
    }
    printf("\n");
  }
  printf("#END\n");
}

void list_dir(const char *path) {
  FF_DIR dir;
  static FILINFO info;
  if (!em_sd_init() || f_opendir(&dir, path) != FR_OK) {
    printf("#ERR cannot open %s\n", path);
    return;
  }
  while (f_readdir(&dir, &info) == FR_OK && info.fname[0])
    printf("#FILE %s %lu %s\n", info.fattrib & AM_DIR ? "dir" : "file", (unsigned long) info.fsize, info.fname);
  f_closedir(&dir);
  printf("#OK\n");
}

void send_file(const char *path) {
  static FIL file;
  UINT got;
  if (!em_sd_init() || f_open(&file, path, FA_READ) != FR_OK) {
    printf("#ERR cannot open %s\n", path);
    return;
  }
  uint32_t size = f_size(&file);
  uint8_t *data = (uint8_t *) em_psram_malloc(size);
  if (data && f_read(&file, data, size, &got) == FR_OK && got == size) {
    printf("#DATA %lu %08lx\n", (unsigned long) size, (unsigned long) esp_rom_crc32_le(0, data, size));
    fflush(stdout);
    uart_write_bytes(port, data, size);
    uart_wait_tx_done(port, portMAX_DELAY);
    printf("\n#OK\n");
  } else {
    printf("#ERR cannot read\n");
  }
  if (data)
    em_psram_free(data);
  f_close(&file);
}

void result(const char *what, int ret) {
  if (ret == 0)
    printf("\n#OK %s\n", what);  // the core prints the ROM name without a line end
  else
    printf("\n#ERR %s %d\n", what, ret);
}

void command() {
  unsigned long a, b;
  char *arg = strchr(line, ' ');
  arg = arg ? arg + 1 : line + strlen(line);   // paths may contain spaces

  if (sscanf(line, "in %lx %lu", &a, &b) == 2) {
    enqueue(a, b);
    printf("#OK\n");
  } else if (!strncmp(line, "ls", 2) && (line[2] == 0 || line[2] == ' ')) {
    list_dir(*arg ? arg : EMUMGR_ROM_DIRECTORY);
  } else if (!strncmp(line, "get ", 4)) {
    send_file(arg);
  } else if (!strncmp(line, "rom ", 4)) {
    gbuffer_t fb;
    em_get_backbuffer(&fb);
    uart_ctrl_pause_emulation();
    result("rom", em_sd_init() ? emumgr_start_rom(arg, fb) : -100);
    uart_ctrl_resume_emulation();
  } else if (!strncmp(line, "save ", 5)) {
    uart_ctrl_pause_emulation();
    result("save", em_sd_init() ? save_state_handler(arg) : -100);
    uart_ctrl_resume_emulation();
  } else if (!strncmp(line, "load ", 5)) {
    uart_ctrl_pause_emulation();
    result("load", em_sd_init() ? load_state_handler(arg) : -100);
    uart_ctrl_resume_emulation();
  } else if (sscanf(line, "baud %lu", &a) == 1) {
    printf("#OK\n");
    fflush(stdout);
    uart_wait_tx_done(port, portMAX_DELAY);
    uart_set_baudrate(port, a);
  } else if (!strcmp(line, "heap")) {
    printf("#OK internal %u (largest %u) psram %u stack %u\n",
           (unsigned) heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
           (unsigned) heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
           (unsigned) heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
           (unsigned) uxTaskGetStackHighWaterMark(NULL));
  } else if (!strcmp(line, "reboot")) {
    printf("#OK\n");
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(50));
    esp_restart();
  } else if (!uart_ctrl_app_command(line)) {
    printf("#ERR unknown command\n");
  }
}

void key(char c) {
  if (escape_state == 1) {
    escape_state = c == '[' || c == 'O' ? 2 : 0;
    return;
  }
  if (escape_state == 2) {
    escape_state = 0;
    switch (c) {
      case 'A': enqueue_key(BUTTON_UP); break;
      case 'B': enqueue_key(BUTTON_DOWN); break;
      case 'C': enqueue_key(BUTTON_RIGHT); break;
      case 'D': enqueue_key(BUTTON_LEFT); break;
    }
    return;
  }

  const bool after_cr = last_was_cr;
  last_was_cr = c == '\r';
  switch (c) {
    case 0x1b: escape_state = 1; break;
    case ':': line_length = 0; break;
    case 'w': enqueue_key(BUTTON_UP); break;
    case 's': enqueue_key(BUTTON_DOWN); break;
    case 'a': enqueue_key(BUTTON_LEFT); break;
    case 'd': enqueue_key(BUTTON_RIGHT); break;
    case '\n':
      if (after_cr)
        break;
      [[fallthrough]];
    case '\r':
    case 'j': enqueue_key(BUTTON_A); break;
    case 'b': enqueue_key(BUTTON_B); break;
    case 'x': enqueue_key(BUTTON_X); break;
    case 'y': enqueue_key(BUTTON_Y); break;
    case 't': enqueue_key(BUTTON_ST); break;
    case 'e': enqueue_key(BUTTON_SEL); break;
    case 'q': enqueue_key(BUTTON_L); break;
    case 'r': enqueue_key(BUTTON_R); break;
    case 'm': enqueue_key(BUTTON_SW); break;
    case 'p': screenshot(); break;
    case 'h':
    case '?': help(); break;
  }
}
}  // namespace

void uart_ctrl_init() {
  if (ready)
    return;
  if (uart_driver_install(port, 4096, 0, 0, NULL, 0) != ESP_OK) {
    printf("#ERR uart driver\n");
    return;
  }
  ready = true;
  help();
}

void uart_ctrl_next_frame() {
  if (!queue_count) {
    pressed = 0;
    return;
  }
  input_t *in = &queue[queue_head];
  pressed = in->mask;
  if (in->frames <= 1) {
    queue_head = (queue_head + 1) % queue_size;
    queue_count--;
  } else {
    in->frames--;
  }
}

void uart_ctrl_poll() {
  if (!ready)
    return;

  char c;
  while (uart_read_bytes(port, &c, 1, 0) == 1) {
    if (line_length < 0) {
      key(c);
    } else if (c == '\r' || c == '\n') {
      line[line_length] = 0;
      line_length = -1;
      last_was_cr = c == '\r';
      command();
    } else if (line_length < (int) sizeof(line) - 1) {
      line[line_length++] = c;
    }
  }
  uart_ctrl_next_frame();
}

bool uart_ctrl_is_pressed(int button) {
  return button == BUTTON_ANY ? pressed != 0 : (pressed >> button) & 1;
}

#else

void uart_ctrl_init() {}
void uart_ctrl_poll() {}
void uart_ctrl_next_frame() {}
bool uart_ctrl_is_pressed(int) { return false; }

#endif
