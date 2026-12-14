/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
#include <stdbool.h>
#include <stdint.h>

// Remote control over the console UART (115200 8N1). Enabled by UART_CONTROL in hwcfg.h
// (devboard only). Same keys as in the Pico Held 2 launcher; PC side: tools/uart_ctl.py
//
// Single keys (type them in any serial monitor), each is a press of 4 frames:
//   w/s/a/d or arrow keys  up/down/left/right
//   Enter or j             A          b x y  B, X, Y
//   t e                    START, SEL q r    L, R
//   m                      SW (open the menu)
//   p                      dump the visible framebuffer (decode with tools/uart_ctl.py)
//   h or ?                 help
// Commands (a line starting with ':'):
//   :in MASK FRAMES    hold the buttons of MASK (hex, bit = BUTTON_* in control.h) for FRAMES frames;
//                      inputs are queued
//   :ls [DIR]          list a directory (default: the ROM directory)
//   :rom PATH          load a ROM (then A on "Launch" if the menu is open)
//   :save PATH, :load PATH   write / read a save state
//   :get PATH          send a file (binary, after a "#DATA size crc" line)
//   :baud RATE         switch the console baud rate
//   :heap  :reboot
//   everything else is passed to uart_ctrl_app_command()
//
// Replies meant for scripts start with '#'.

void uart_ctrl_init();
// Call once per frame: reads the UART and advances the queued inputs by one frame.
void uart_ctrl_poll();
// Advance the queued inputs only (benchmark loop)
void uart_ctrl_next_frame();
bool uart_ctrl_is_pressed(int button);

// The application may implement this (weak default: unknown command). Runs between two frames.
bool uart_ctrl_app_command(const char* line);
// Called before / after commands that touch the emulator state
void uart_ctrl_pause_emulation();
void uart_ctrl_resume_emulation();
