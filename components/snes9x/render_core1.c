/* This file is part of Snes9x. See LICENSE file. */

/*
 * Second copy of the renderer for core 1 (see render_core1.h).
 *
 * gfx.c and tile.c are compiled again with:
 *  - their own render state: GFX -> GFX1, TBG -> TBG1, and their own static
 *    variables (tile renderer pointers, Mode 7 depths, ...)
 *  - every global function renamed to c1_*
 *  - the shared tables (LineData, frame buffer pointers, tile bit masks) only
 *    declared, not defined again (RENDER_CORE1_COPY)
 *  - code in flash, except the hottest few functions, which get a RAM section
 *    (core 0 keeps its copy of the hot code in RAM)
 */
#if RENDER_ON_CORE1

#define RENDER_CORE1_COPY 1

#include "platform.h"
#undef __not_in_flash_func
#define __not_in_flash_func(x) x

#include <stdint.h>

/* per core render state */
#define GFX  GFX1
#define TBG  TBG1

/* global functions of gfx.c and tile.c */
#define DrawClippedTile16               c1_DrawClippedTile16
#define DrawClippedTile16Add            c1_DrawClippedTile16Add
#define DrawClippedTile16Add1_2         c1_DrawClippedTile16Add1_2
#define DrawClippedTile16FixedAdd1_2    c1_DrawClippedTile16FixedAdd1_2
#define DrawClippedTile16FixedSub1_2    c1_DrawClippedTile16FixedSub1_2
#define DrawClippedTile16HalfWidth      c1_DrawClippedTile16HalfWidth
#define DrawClippedTile16Sub            c1_DrawClippedTile16Sub
#define DrawClippedTile16Sub1_2         c1_DrawClippedTile16Sub1_2
#define DrawClippedTile16x2             c1_DrawClippedTile16x2
#define DrawClippedTile16x2x2           c1_DrawClippedTile16x2x2
#define DrawLargePixel16                c1_DrawLargePixel16
#define DrawLargePixel16Add             c1_DrawLargePixel16Add
#define DrawLargePixel16Add1_2          c1_DrawLargePixel16Add1_2
#define DrawLargePixel16HalfWidth       c1_DrawLargePixel16HalfWidth
#define DrawLargePixel16Sub             c1_DrawLargePixel16Sub
#define DrawLargePixel16Sub1_2          c1_DrawLargePixel16Sub1_2
#define DrawTile16                      c1_DrawTile16
#define DrawTile16Add                   c1_DrawTile16Add
#define DrawTile16Add1_2                c1_DrawTile16Add1_2
#define DrawTile16FixedAdd1_2           c1_DrawTile16FixedAdd1_2
#define DrawTile16FixedSub1_2           c1_DrawTile16FixedSub1_2
#define DrawTile16HalfWidth             c1_DrawTile16HalfWidth
#define DrawTile16Sub                   c1_DrawTile16Sub
#define DrawTile16Sub1_2                c1_DrawTile16Sub1_2
#define DrawTile16x2                    c1_DrawTile16x2
#define DrawTile16x2x2                  c1_DrawTile16x2x2
#define RenderLine                      c1_RenderLine
#define S9xBuildDirectColourMaps        c1_S9xBuildDirectColourMaps
#define S9xBuildTileBitmasks            c1_S9xBuildTileBitmasks
#define S9xDeinitGFX                    c1_S9xDeinitGFX
#define S9xEndScreenRefresh             c1_S9xEndScreenRefresh
#define S9xInitGFX                      c1_S9xInitGFX
#define S9xRenderLines                  c1_S9xRenderLines
#define S9xSetFrameBuffers              c1_S9xSetFrameBuffers
#define S9xSetupOBJ                     c1_S9xSetupOBJ
#define S9xStartScreenRefresh           c1_S9xStartScreenRefresh
#define S9xUpdateScreen                 c1_S9xUpdateScreen
#define SelectTileRenderer              c1_SelectTileRenderer
#define WRITE_4PIXELS16                 c1_WRITE_4PIXELS16
#define WRITE_4PIXELS16_ADDF1_2         c1_WRITE_4PIXELS16_ADDF1_2
#define WRITE_4PIXELS16_FLIPPED         c1_WRITE_4PIXELS16_FLIPPED
#define WRITE_4PIXELS16_FLIPPED_ADDF1_2 c1_WRITE_4PIXELS16_FLIPPED_ADDF1_2
#define WRITE_4PIXELS16_FLIPPED_HALFWIDTH c1_WRITE_4PIXELS16_FLIPPED_HALFWIDTH
#define WRITE_4PIXELS16_FLIPPED_SUB     c1_WRITE_4PIXELS16_FLIPPED_SUB
#define WRITE_4PIXELS16_FLIPPED_SUBF1_2 c1_WRITE_4PIXELS16_FLIPPED_SUBF1_2
#define WRITE_4PIXELS16_FLIPPEDx2       c1_WRITE_4PIXELS16_FLIPPEDx2
#define WRITE_4PIXELS16_FLIPPEDx2x2     c1_WRITE_4PIXELS16_FLIPPEDx2x2
#define WRITE_4PIXELS16_HALFWIDTH       c1_WRITE_4PIXELS16_HALFWIDTH
#define WRITE_4PIXELS16_SUB             c1_WRITE_4PIXELS16_SUB
#define WRITE_4PIXELS16_SUB1_2          c1_WRITE_4PIXELS16_SUB1_2
#define WRITE_4PIXELS16_SUBF1_2         c1_WRITE_4PIXELS16_SUBF1_2
#define WRITE_4PIXELS16x2               c1_WRITE_4PIXELS16x2
#define WRITE_4PIXELS16x2x2             c1_WRITE_4PIXELS16x2x2

#include "snes9x.h"
#include "gfx.h"

/* the render state of core 1 */
SGFX GFX1;
SBG  TBG1;

/* the hottest functions of the core 1 copy in RAM (a prior declaration with a
 * section attribute applies to the definition in gfx.c / tile.c) */
#if SNES_CODE_IN_RAM
#define C1_RAM(name) __attribute__((section(".iram1.snes9x.c1_" #name)))
#else
#define C1_RAM(name)
#endif
void DrawTile16(uint32_t Tile, int32_t Offset, uint32_t StartLine, uint32_t LineCount) C1_RAM(DrawTile16);
void DrawClippedTile16(uint32_t Tile, int32_t Offset, uint32_t StartPixel, uint32_t Width, uint32_t StartLine, uint32_t LineCount) C1_RAM(DrawClippedTile16);
void WRITE_4PIXELS16(int32_t Offset, uint8_t* Pixels, uint16_t* ScreenColors) C1_RAM(WRITE_4PIXELS16);
void WRITE_4PIXELS16_FLIPPED(int32_t Offset, uint8_t* Pixels, uint16_t* ScreenColors) C1_RAM(WRITE_4PIXELS16_FLIPPED);
static uint8_t ConvertTile(uint8_t* pCache, uint32_t TileAddr) C1_RAM(ConvertTile);

#include "gfx.c"
#include "tile.c"

#endif /* RENDER_ON_CORE1 */
