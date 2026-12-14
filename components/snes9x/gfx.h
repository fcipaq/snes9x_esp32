/* This file is part of Snes9x. See LICENSE file. */

#ifndef _GFX_H_
#define _GFX_H_

#include "port.h"
#include "ppu.h"
#include "snes9x.h"


void S9xStartScreenRefresh(void);
void S9xDrawScanLine(uint8_t Line);
void S9xEndScreenRefresh(void);
void S9xSetupOBJ(void);
void S9xUpdateScreen(void);
void RenderLine(uint8_t line);
void S9xBuildDirectColourMaps(void);
void S9xBuildTileBitmasks(void);

bool S9xInitGFX(void);
void S9xDeinitGFX(void);

typedef struct
{
   uint8_t*    Screen;
   uint8_t*    SubScreen;
   uint8_t*    ZBuffer;
   uint8_t*    SubZBuffer;
   uint32_t    Pitch;

   int32_t     Delta;
   uint16_t*   ZERO;
   uint32_t    RealPitch;  /* True pitch of Screen buffer. */
   uint32_t    Pitch2;     /* Same as RealPitch except while using speed up hack for Glide. */
   uint32_t    ZPitch;     /* Pitch of ZBuffer */
   uint32_t    PPL;        /* Number of pixels on each of Screen buffer */
   uint32_t    PPLx2;
   uint32_t    PixSize;
   uint8_t*    S;
   uint8_t*    DB;
   ptrdiff_t   DepthDelta;
   uint8_t     Z1;         /* Depth for comparison */
   uint8_t     Z2;         /* Depth to save */
   uint32_t    FixedColour;
   uint32_t    StartY;
   uint32_t    EndY;
   ClipData*   pCurrentClip;
   uint32_t    Mode7Mask;
   uint32_t    Mode7PriorityMask;
   uint8_t     r212c;
   uint8_t     r212d;
   uint8_t     r2130;
   uint8_t     r2131;
   bool        Pseudo;
} SGFX;

/* Sprite tables, built by S9xSetupOBJ before rendering and only read while
 * rendering. Kept out of SGFX so the render state (GFX) is small enough to give
 * each render core its own copy (see render_core1.c). */
typedef struct
{
   uint8_t     OBJWidths[128];
   uint8_t     OBJVisibleTiles[128];

   struct
   {
      uint8_t RTOFlags;
      int16_t Tiles;

      struct
      {
         int8_t  Sprite;
         uint8_t Line;
      } OBJ[32];
   } OBJLines [SNES_HEIGHT_EXTENDED];
} SGFXOBJ;

extern SGFXOBJ GFXOBJ;

/* Render lines starty..endy of the current batch (everything S9xUpdateScreen does
 * after its setup). Uses only the render state in GFX/TBG, so a second copy of the
 * renderer with its own GFX/TBG can run it on core 1 for other lines. */
void S9xRenderLines(uint32_t starty, uint32_t endy);

/* External port interface which must be implemented or initialised for each port. */
extern SGFX GFX;

/* ----- Pico Held 2: 240 x 240 output -----
 * The LCD shows 240 x 240 pixels. Only SNES columns 8..247 are visible, so the
 * renderer only ever writes those columns: the screen and z buffers are 240
 * pixels wide and GFX.Screen / GFX.ZBuffer point 8 pixels before the start of
 * a row, so SNES x coordinates can be used unchanged. Every write is limited
 * to [SNES_VIS_LEFT, SNES_VIS_RIGHT) through the clip windows (clip.c) and the
 * full-row loops in gfx.c.
 * 224 line games are centred (8 black lines above and below), 239 line games
 * use rows 0..238 of the frame buffer. */
#define SNES_VIS_LEFT   8
#define SNES_VIS_RIGHT  248
#define SNES_VIS_WIDTH  (SNES_VIS_RIGHT - SNES_VIS_LEFT)
#define SNES_FB_HEIGHT  240

/* Set by the port before each frame: the 240 x 240 frame buffer (and an
 * optional separate sub screen buffer of the same size, NULL = use the frame
 * buffer), and the two 240 x SNES_HEIGHT_EXTENDED z buffers. */
extern uint8_t* S9xFrameBuffer;
extern uint8_t* S9xSubFrameBuffer;
extern uint8_t* S9xZBufferMem;
extern uint8_t* S9xSubZBufferMem;
void S9xSetFrameBuffers(uint8_t* fb, uint8_t* sub_fb);

/* Where the sub screen is drawn. Sharing the frame buffer avoids the PSRAM
 * traffic of a separate buffer (sub_fb of S9xSetFrameBuffers) and is fine for
 * most games, but wrong in some cases of colour math. The separate buffer can
 * cost a lot of speed (Super Mario World intro: 50 -> 25 fps even with
 * SUBSCREEN_COLOUR_MATH), so sharing is the default. */
enum
{
   SUBSCREEN_SHARED      = 0,   /* always share the frame buffer (default) */
   SUBSCREEN_COLOUR_MATH = 1,   /* separate buffer only for batches with colour math */
   SUBSCREEN_SEPARATE    = 2    /* always the separate buffer */
};
extern int S9xSubScreenMode;

typedef struct
{
   struct
   {
      uint16_t VOffset;
      uint16_t HOffset;
   } BG [4];
} SLineData;

#define H_FLIP 0x4000
#define V_FLIP 0x8000
#define BLANK_TILE 2

typedef struct
{
   uint32_t TileSize;
   uint32_t BitShift;
   uint32_t TileShift;
   uint32_t TileAddress;
   uint32_t NameSelect;
   uint32_t SCBase;
   uint32_t StartPalette;
   uint32_t PaletteShift;
   uint32_t PaletteMask;
   uint8_t  Depth;
   uint8_t* Buffer;
   uint8_t* Buffered;
   bool     DirectColourMode;
   uint16_t* ScreenColors;   /* IPPU.ScreenColors, or a raster palette (ppu.h) */
} SBG;

typedef struct
{
   int16_t MatrixA;
   int16_t MatrixB;
   int16_t MatrixC;
   int16_t MatrixD;
   int16_t CentreX;
   int16_t CentreY;
} SLineMatrixData;

extern SLineData LineData[240];
extern SLineMatrixData LineMatrixData[240];
extern SBG TBG;   /* tile renderer state of the current layer (was BG) */
extern uint16_t DirectColourMaps [8][256];

/* Could use BSWAP instruction on Intel port... */
#define SWAP_DWORD(dword) dword = ((((dword) & 0x000000ff) << 24) \
                                |  (((dword) & 0x0000ff00) <<  8) \
                                |  (((dword) & 0x00ff0000) >>  8) \
                                |  (((dword) & 0xff000000) >> 24))

#ifdef FAST_LSB_WORD_ACCESS
#define READ_2BYTES(s)     (*(uint16_t *) (s))
#define WRITE_2BYTES(s, d)  *(uint16_t *) (s) = (d)
#elif defined(MSB_FIRST)
#define READ_2BYTES(s)     (*(uint8_t *) (s) | (*((uint8_t *) (s) + 1) << 8))
#define WRITE_2BYTES(s, d)  *(uint8_t *) (s) = (d), *((uint8_t *) (s) + 1) = (d) >> 8
#else
#define READ_2BYTES(s)     (*(uint16_t *) (s))
#define WRITE_2BYTES(s, d)  *(uint16_t *) (s) = (d)
#endif

#define SUB_SCREEN_DEPTH 0
#define MAIN_SCREEN_DEPTH 32

static INLINE uint16_t COLOR_ADD(uint16_t C1, uint16_t C2)
{
	const int RED_MASK   = 0x1F << RED_SHIFT_BITS;
	const int GREEN_MASK = 0x1F << GREEN_SHIFT_BITS;
	const int BLUE_MASK  = 0x1F;

	int rb          = (C1 & (RED_MASK | BLUE_MASK)) + (C2 & (RED_MASK | BLUE_MASK));
	int rbcarry     = rb & ((0x20 << RED_SHIFT_BITS) | (0x20 << 0));
	int g           = (C1 & (GREEN_MASK)) + (C2 & (GREEN_MASK));
	int rgbsaturate = (((g & (0x20 << GREEN_SHIFT_BITS)) | rbcarry) >> 5) * 0x1f;
	uint16_t retval = (rb & (RED_MASK | BLUE_MASK)) | (g & GREEN_MASK) | rgbsaturate;

#if GREEN_SHIFT_BITS == 6
	retval         |= (retval & 0x0400) >> 5;
#endif

	return retval;
}

#define COLOR_ADD1_2(C1, C2) \
(((((C1) & RGB_REMOVE_LOW_BITS_MASK) + \
          ((C2) & RGB_REMOVE_LOW_BITS_MASK)) >> 1) + \
         (((C1) & (C2) & RGB_LOW_BITS_MASK) | ALPHA_BITS_MASK))

static INLINE uint16_t COLOR_SUB(uint16_t C1, uint16_t C2)
{
	int rb1         = (C1 & (THIRD_COLOR_MASK | FIRST_COLOR_MASK)) | ((0x20 << 0) | (0x20 << RED_SHIFT_BITS));
	int rb2         = C2 & (THIRD_COLOR_MASK | FIRST_COLOR_MASK);
	int rb          = rb1 - rb2;
	int rbcarry     = rb & ((0x20 << RED_SHIFT_BITS) | (0x20 << 0));
	int g           = ((C1 & (SECOND_COLOR_MASK)) | (0x20 << GREEN_SHIFT_BITS)) - (C2 & (SECOND_COLOR_MASK));
	int rgbsaturate = (((g & (0x20 << GREEN_SHIFT_BITS)) | rbcarry) >> 5) * 0x1f;
	uint16_t retval = ((rb & (THIRD_COLOR_MASK | FIRST_COLOR_MASK)) | (g & SECOND_COLOR_MASK)) & rgbsaturate;

#if GREEN_SHIFT_BITS == 6
	retval         |= (retval & 0x0400) >> 5;
#endif

	return retval;
}

/* Subtract and halve. The original code looked the result up in a 128 kB table
 * (GFX.ZERO), which this port never allocates - GFX.ZERO was NULL and any game
 * using subtractive half colour math crashed (e.g. Donkey Kong Country). This
 * computes exactly what the table contained (see the disabled code in
 * S9xInitGFX): for each colour field of the index, keep it without its top bit
 * if the top bit is set (the subtraction did not go negative), else 0. */
static INLINE uint16_t COLOR_SUB1_2(uint16_t C1, uint16_t C2)
{
   uint32_t C = ((((uint32_t) C1) | RGB_HI_BITS_MASKx2) - (((uint32_t) C2) & RGB_REMOVE_LOW_BITS_MASK)) >> 1;
   uint32_t r = (C >> 11) & 0x1f;          /* BUILD_PIXEL2 layout: 5 / 6 / 5 bits */
   uint32_t g = (C >> 5) & 0x3f;
   uint32_t b = C & 0x1f;
   r = (r & 0x10) ? (r & ~0x10u) : 0;
   g = (g & GREEN_HI_BIT) ? (g & ~(uint32_t) GREEN_HI_BIT) : 0;
   b = (b & 0x10) ? (b & ~0x10u) : 0;
   return (uint16_t) BUILD_PIXEL2(r, g, b);
}

typedef void (*NormalTileRenderer)(uint32_t Tile, int32_t Offset, uint32_t StartLine, uint32_t LineCount);
typedef void (*ClippedTileRenderer)(uint32_t Tile, int32_t Offset, uint32_t StartPixel, uint32_t Width, uint32_t StartLine, uint32_t LineCount);
typedef void (*LargePixelRenderer)(uint32_t Tile, int32_t Offset, uint32_t StartPixel, uint32_t Pixels, uint32_t StartLine, uint32_t LineCount);
#endif
