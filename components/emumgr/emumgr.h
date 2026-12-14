/*
 * emumgr - emulation manager for GWENESIS on the Pico Held
 *
 * Copyright (C) 2023 Daniel Kammer (daniel.kammer@web.de)
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 */
 
#ifndef EMUMGR_H
#define EMUMGR_H

#define STR_VERSION "v0.9"

#include "gbuffers.h"

typedef struct {
  volatile int volume;
  volatile bool muted;
  int brightness;
  bool show_bat;
  bool show_fps;
  bool manual_framedrop;
  bool copy_rom_to_flash;
  int subscreen_mode;   // SUBSCREEN_* in snes9x/gfx.h
  bool vsync;
  int region;
} emulator_state_t;

#define EMUMGR_ROM_DIRECTORY "roms/snes/"

void emumgr_menu(gbuffer_t fb);
int emumgr_start_rom(char* filename, gbuffer_t fb);   // load a ROM from SD and reset; 0 = success
int save_state_handler(char* filename);
int load_state_handler(char* filename);
void em_lcd_refresh();
void draw_battery(int x, int y, int percent, gbuffer_t fb_back);

#endif //EMUMGR_H
