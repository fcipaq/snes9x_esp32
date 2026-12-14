#pragma once

#include <stdbool.h>
#include <stdint.h>

bool S9xSaveState();
bool S9xLoadState();
void S9xRelocateAPUPointers(uint8_t* local_ram);  // see save.c
