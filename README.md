# This is Snes9x running on Pico Held 2 ESP32-P4 edition

(ESP32-P4-Function-EV-Board is also supported)

This is based on [this](https://github.com/ducalex/retro-go/) repo.

Features:

- Snes9x emualtion
- load/save state support with thumbnails
- brightness/volume adjustment
- battery status indicator
- some settings available
- Limited USB-HID controller support

Building:

Tested on ESP-IDF v5.4

- Pick your hardware platform (in components/engine/hwcfg.h)
- Just build and flash with ESP-IDF (idf.py flash)


Dual core emulation:

The emulation task runs on core 1, a helper task on core 0 runs the SPC700 and renders part of each picture. Both can be
switched off for debugging with `idf.py -DAPU_ON_CORE1=0 -DRENDER_ON_CORE1=0 build`. Rendering on both cores gives exactly
the same picture. With the SPC700 on the other core, the timing of some games shifts slightly (seen in Chrono Trigger).

Development board:

`idf.py -B build_devboard -DHW_CONFIG=0 build` builds for the ESP32-P4-Function-EV-Board without editing hwcfg.h. The
picture is rotated like on the Pico Held 2, and the emulator is controlled over the console UART
(components/emumgr/uart_ctrl.h), by hand or with tools/uart_ctl.py (needs pyserial):

- `uart_ctl.py keys ddj` presses buttons, `uart_ctl.py shot out.png` takes a screenshot
- `uart_ctl.py cmd "rom roms/snes/game.sfc"`, also `load FILE`, `save FILE`, `ls DIR`, `region auto|pal|ntsc`
- `uart_ctl.py cmd "bench 300"` measures the time per frame, `benchcrc 300` also prints a checksum of all pictures
- `uart_ctl.py prof 5` profiles both cores
