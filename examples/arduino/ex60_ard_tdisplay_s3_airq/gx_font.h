// gx_font.h - 4bpp anti-aliased bitmap font format used by the Galaxy UI renderer
// (fonts are generated offline from TrueType with FreeType, see README)
#pragma once
#include <stdint.h>

typedef struct {
  uint32_t off;   // offset into bitmap (bytes); 2 pixels per byte, high nibble first
  uint8_t  w, h;  // bitmap size in pixels
  uint8_t  adv;   // horizontal advance in pixels
  int8_t   dx;    // left bearing (pixels from pen x)
  int8_t   dy;    // top offset relative to baseline (negative = above)
} GxGlyph;

typedef struct {
  const uint8_t* bmp;
  const GxGlyph* glyph;
  uint8_t first, last;  // character range (0x7F slot holds the degree sign)
  uint8_t ascent, descent;
} GxFont;
