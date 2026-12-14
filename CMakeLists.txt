
# (Automatically converted from project Makefile by convert_to_cmake.py.)

# The following lines of boilerplate have to be in your project's CMakeLists
# in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.5)


include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# Optional: select the hardware without editing components/engine/hwcfg.h, e.g.
#   idf.py -B build_devboard -DHW_CONFIG=0 build
if(DEFINED HW_CONFIG)
  idf_build_set_property(COMPILE_DEFINITIONS "HW_CONFIG=${HW_CONFIG}" APPEND)
endif()

# Dual core emulation. The emulation task runs on ESP32 core 1, a helper task on core 0 (see
# main/main.cpp). In components/snes9x (shared with picoheld2_rp2350_snes9x) "core 0" means the
# emulation task and "core 1" the helper. Set for the whole project: main.cpp needs them, too.
option(APU_ON_CORE1 "Emulate the SPC700 in the helper task on the other core" ON)
option(RENDER_ON_CORE1 "Split rendering between both cores" ON)
idf_build_set_property(COMPILE_DEFINITIONS "APU_ON_CORE1=$<BOOL:${APU_ON_CORE1}>" APPEND)
idf_build_set_property(COMPILE_DEFINITIONS "RENDER_ON_CORE1=$<BOOL:${RENDER_ON_CORE1}>" APPEND)

project(snes9x_p2)

#set (CMAKE_CXX_FLAGS "-mlongcalls")
#set (CMAKE_C_FLAGS "-mlongcalls")

#idf_build_set_property(COMPILE_OPTIONS "-O3" APPEND)
#idf_build_set_property(COMPILE_OPTIONS "-Wno-error=maybe-uninitialized" APPEND)

