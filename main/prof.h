/* SPDX-License-Identifier: GPL-3.0-or-later */
#pragma once
// PC sampling profiler, only built with UART_CONTROL (devboard). A high priority timer
// interrupt on each core stores the interrupted program counter in PSRAM; ":prof stop"
// sends the samples, tools/uart_ctl.py prof turns them into a per function report.
void prof_start();
void prof_stop_and_dump();
