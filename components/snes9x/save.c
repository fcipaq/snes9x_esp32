/* This file is part of Snes9x. See LICENSE file. */

#include "snes9x.h"
#include "memmap.h"
#include "ppu.h"
#include "cpuexec.h"
#include "apu.h"
#include "dma.h"
#include "display.h"
#include "srtc.h"
#include "soundux.h"

static const char header[16] = "SNES9X_000000002";


bool S9xSaveState(const char *filename)
{
   size_t chunks = 0;
	#if 0
	   #error Turn SRAM back on

   FILE *fp = NULL;

   if (!(fp = fopen(filename, "wb")))
      return false;

   chunks += fwrite(&header, sizeof(header), 1, fp);
   chunks += fwrite(&CPU, sizeof(CPU), 1, fp);
   chunks += fwrite(&ICPU, sizeof(ICPU), 1, fp);
   chunks += fwrite(&PPU, sizeof(PPU), 1, fp);
   chunks += fwrite(&DMA, sizeof(DMA), 1, fp);
   chunks += fwrite(Memory.VRAM, VRAM_SIZE, 1, fp);
   chunks += fwrite(Memory.RAM, RAM_SIZE, 1, fp);
   chunks += fwrite(Memory.SRAM, SRAM_SIZE, 1, fp);
   chunks += fwrite(Memory.FillRAM, FILLRAM_SIZE, 1, fp);
   chunks += fwrite(&APU, sizeof(APU), 1, fp);
   chunks += fwrite(&IAPU, sizeof(IAPU), 1, fp);
   chunks += fwrite(IAPU.RAM, 0x10000, 1, fp);
   chunks += fwrite(&SoundData, sizeof(SoundData), 1, fp);

   printf("Saved chunks = %d\n", chunks);

   fclose(fp);
#endif
   return chunks == 13;
}

// Save states store the SPC700 pointers (IAPU.PC, .RAM, .DirectPage, .WaitAddress1/2)
// as plain addresses, which differ between platforms (RP2350, ESP32-P4) and builds.
// Call this right after IAPU has been read from a save state and BEFORE the 64 kB of
// SPC700 RAM are read into IAPU.RAM: it restores IAPU.RAM to this machine's buffer
// (local_ram, i.e. IAPU.RAM before the state was read) and moves the other pointers
// along with it.
static uint8_t* relocate(uint8_t* p, uintptr_t old_ram, uint8_t* new_ram)
{
   if (!p)
      return NULL;
   return new_ram + (((uintptr_t) p - old_ram) & 0xffff);   // the SPC700 sees 64 kB
}

void S9xRelocateAPUPointers(uint8_t* local_ram)
{
   uintptr_t old_ram = (uintptr_t) IAPU.RAM;

   IAPU.RAM = local_ram;
   IAPU.PC = relocate(IAPU.PC, old_ram, local_ram);
   IAPU.DirectPage = relocate(IAPU.DirectPage, old_ram, local_ram);
   IAPU.WaitAddress1 = relocate(IAPU.WaitAddress1, old_ram, local_ram);
   IAPU.WaitAddress2 = relocate(IAPU.WaitAddress2, old_ram, local_ram);
}

bool S9xLoadState(const char *filename)
{
#if 0
   uint8_t buffer[512];
   size_t chunks = 0;
   FILE *fp = NULL;

   if (!(fp = fopen(filename, "rb")))
      return false;

   if (!fread(buffer, 16, 1, fp) || memcmp(header, buffer, sizeof(header)) != 0)
   {
      printf("Wrong header found\n");
      goto fail;
   }

   // At this point we can't go back and a failure will corrupt the state anyway
   S9xReset();

   chunks += fread(&CPU, sizeof(CPU), 1, fp);
   chunks += fread(&ICPU, sizeof(ICPU), 1, fp);
   chunks += fread(&PPU, sizeof(PPU), 1, fp);
   chunks += fread(&DMA, sizeof(DMA), 1, fp);
   chunks += fread(Memory.VRAM, VRAM_SIZE, 1, fp);
   chunks += fread(Memory.RAM, RAM_SIZE, 1, fp);
   chunks += fread(Memory.SRAM, SRAM_SIZE, 1, fp);
   chunks += fread(Memory.FillRAM, FILLRAM_SIZE, 1, fp);
   chunks += fread(&APU, sizeof(APU), 1, fp);
   chunks += fread(&IAPU, sizeof(IAPU), 1, fp);
   chunks += fread(IAPU.RAM, 0x10000, 1, fp);
   chunks += fread(&SoundData, sizeof(SoundData), 1, fp);

   printf("Loaded chunks = %d\n", chunks);

#endif

   // Pointers in the loaded structs are addresses of the machine (and build) that
   // saved the state. The SPC700 pointers were relocated by S9xRelocateAPUPointers();
   // the CPU pointers are rebuilt below, the sound channels' echo_buf_ptr by
   // S9xFixSoundAfterSnapshotLoad() (S9xSetEchoDelay -> S9xSetEchoEnable).
   CPU.PCAtOpcodeStart = NULL;
   CPU.WaitAddress = NULL;   // only a speed hack (idle loop detection)

   FixROMSpeed();
   IPPU.ColorsChanged = true;
   IPPU.OBJChanged = true;
   CPU.InDMA = false;
   S9xFixColourBrightness();
   S9xAPUUnpackStatus();
   S9xFixSoundAfterSnapshotLoad();
   ICPU.ShiftedPB = ICPU.Registers.PB << 16;
   ICPU.ShiftedDB = ICPU.Registers.DB << 16;
   S9xSetPCBase(ICPU.ShiftedPB + ICPU.Registers.PC);
   S9xUnpackStatus();
   S9xFixCycles();
   S9xReschedule();

   return true;
}
