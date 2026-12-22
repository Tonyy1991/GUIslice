// =============================================================================
// gx_gfx.h - "Galaxy" software renderer for small TFTs (GUIslice ex60)
//
// - All drawing is done in RGB888 into a band buffer (GxCanvas), then the
//   band is converted to RGB565 with ordered dithering and pushed to the
//   display through a user supplied callback (gxSetPushFn).
// - Every primitive is anti-aliased (signed-distance based coverage), so
//   rings, curves, cards and text have soft, smooth edges.
// - Pure C++ / no Arduino dependency: the same code renders the on-device UI
//   and the desktop preview.
//
// Performance notes (the target has a single precision FPU, but sqrtf,
// atan2f, sinf/cosf and float division are library calls there):
// - the hot loops avoid those calls for every pixel whose result is known
//   without them, and fall back to the plain formula whenever a cheaper test
//   is not decisive. The fall-back keeps the output bit-identical to the
//   straightforward per-pixel evaluation.
// - not re-entrant: one renderer, one task (file-static state, gxPlot keeps a
//   static tangent buffer).
// =============================================================================
#pragma once
#ifndef GX_GFX_H
#define GX_GFX_H

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "gx_font.h"

#ifndef GX_SCREEN_W
#define GX_SCREEN_W 320
#endif
#ifndef GX_SCREEN_H
#define GX_SCREEN_H 170
#endif

// Tiny helpers that sit inside per-pixel loops must really be inlined; a
// size-optimising build (-Os) would otherwise turn each of them into a call.
#if defined(__GNUC__) || defined(__clang__)
#define GX_INLINE static inline __attribute__((always_inline))
#define GX_NOINLINE static inline __attribute__((noinline))
#else
#define GX_INLINE static inline
#define GX_NOINLINE static inline
#endif

// -----------------------------------------------------------------------------
// Basic types
// -----------------------------------------------------------------------------
typedef uint32_t GxRGB;  // 0x00RRGGBB
#define GX_RGB(r, g, b) ((GxRGB)((((uint32_t)(r) & 0xFF) << 16) | (((uint32_t)(g) & 0xFF) << 8) | ((uint32_t)(b) & 0xFF)))

static inline int gxR(GxRGB c) { return (int)((c >> 16) & 0xFF); }
static inline int gxG(GxRGB c) { return (int)((c >> 8) & 0xFF); }
static inline int gxB(GxRGB c) { return (int)(c & 0xFF); }

struct GxRect {
  int16_t x, y, w, h;
};

// A horizontal band of the screen that is being composed.
struct GxCanvas {
  int16_t x0, y0, w, h;  // screen position / size of the band
  GxRGB* px;             // w*h pixels, row-major
};

// NaN maps to lo, so a NaN can never get past a clamp (it would otherwise end
// up in a float -> int conversion or an array index further down).
static inline float gxClampf(float v, float lo, float hi) { return !(v >= lo) ? lo : (v > hi ? hi : v); }
static inline int gxClampi(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }
static inline float gxSmooth01(float t) { t = gxClampf(t, 0.f, 1.f); return t * t * (3.f - 2.f * t); }

static inline GxRGB gxLerp(GxRGB a, GxRGB b, float t) {
  t = gxClampf(t, 0.f, 1.f);
  int r = (int)(gxR(a) + (gxR(b) - gxR(a)) * t + 0.5f);
  int g = (int)(gxG(a) + (gxG(b) - gxG(a)) * t + 0.5f);
  int bb = (int)(gxB(a) + (gxB(b) - gxB(a)) * t + 0.5f);
  return GX_RGB(r, g, bb);
}

// Multi-stop gradient: stops[i] at positions i/(n-1)
static inline GxRGB gxGrad(const GxRGB* stops, int n, float t) {
  t = gxClampf(t, 0.f, 1.f);
  if (n <= 1) return stops[0];
  float f = t * (float)(n - 1);
  int i = (int)f;
  if (i >= n - 1) return stops[n - 1];
  return gxLerp(stops[i], stops[i + 1], f - (float)i);
}

// -----------------------------------------------------------------------------
// Pixel operations
// -----------------------------------------------------------------------------
static inline bool gxInside(const GxCanvas& cv, int x, int y) {
  return x >= cv.x0 && y >= cv.y0 && x < cv.x0 + cv.w && y < cv.y0 + cv.h;
}
static inline GxRGB* gxPx(const GxCanvas& cv, int x, int y) {
  return &cv.px[(y - cv.y0) * cv.w + (x - cv.x0)];
}

// Unchecked blenders used by the inner loops. a256 = 0..256 (256 = opaque).
// Red and blue are processed together in one 32 bit word (each product fits
// in 16 bits, so the two fields cannot disturb each other); the result is the
// same as the per-channel (dst * (256 - a) + src * a) >> 8.
GX_INLINE void gxMixPx(GxRGB* p, GxRGB c, uint32_t a256) {
  const uint32_t d = *p, ia = 256u - a256;
  const uint32_t rb = (((d & 0xFF00FFu) * ia + (c & 0xFF00FFu) * a256) >> 8) & 0xFF00FFu;
  const uint32_t g = (((d & 0x00FF00u) * ia + (c & 0x00FF00u) * a256) >> 8) & 0x00FF00u;
  *p = rb | g;
}
// Saturating add of (c * a256) >> 8
GX_INLINE void gxAddPx(GxRGB* p, GxRGB c, uint32_t a256) {
  const uint32_t d = *p;
  uint32_t rb = (d & 0xFF00FFu) + ((((c & 0xFF00FFu) * a256) >> 8) & 0xFF00FFu);  // 9 bit fields
  const uint32_t ov = rb & 0x01000100u;                                           // carry of each field
  rb = (rb | (ov - (ov >> 8))) & 0xFF00FFu;                                       // carry -> 0xFF
  uint32_t g = (d & 0x00FF00u) + ((((c & 0x00FF00u) * a256) >> 8) & 0x00FF00u);
  if (g > 0x00FF00u) g = 0x00FF00u;
  *p = rb | g;
}
// alpha 1..255 -> 1..256
GX_INLINE uint32_t gxA256(int a) { return (uint32_t)(a + (a >> 7)); }

// Normal "over" blend, alpha 0..255 (bounds checked against the band)
static inline void gxBlend(GxCanvas& cv, int x, int y, GxRGB c, int a) {
  if (a <= 0 || !gxInside(cv, x, y)) return;
  if (a > 255) a = 255;
  gxMixPx(gxPx(cv, x, y), c, gxA256(a));
}

// Additive blend (light / glow), alpha 0..255 (bounds checked against the band)
static inline void gxAdd(GxCanvas& cv, int x, int y, GxRGB c, int a) {
  if (a <= 0 || !gxInside(cv, x, y)) return;
  if (a > 255) a = 255;
  gxAddPx(gxPx(cv, x, y), c, gxA256(a));
}

// Same two operations for a pixel that is already known to be inside the band
GX_INLINE void gxBlendAt(GxRGB* p, GxRGB c, int a) {
  if (a <= 0) return;
  if (a > 255) a = 255;
  gxMixPx(p, c, gxA256(a));
}
GX_INLINE void gxAddAt(GxRGB* p, GxRGB c, int a) {
  if (a <= 0) return;
  if (a > 255) a = 255;
  gxAddPx(p, c, gxA256(a));
}

// Coverage (0..1) helper -> alpha
static inline int gxCovA(float cov, int a) { return (int)(gxClampf(cov, 0.f, 1.f) * (float)a + 0.5f); }

// Alpha arguments are meant to be 0..255. Larger values act like 255 on fully
// covered pixels and are scaled by the coverage / falloff before the clamp,
// which the drawing functions keep doing; this limit only makes sure that an
// absurd value cannot overflow the float -> int conversions on the way.
#define GX_ALPHA_MAX (1 << 20)
GX_INLINE int gxAlphaIn(int a) { return a > GX_ALPHA_MAX ? GX_ALPHA_MAX : a; }

// Clip a rectangle to the band; returns false if empty
static inline bool gxClip(const GxCanvas& cv, int& x0, int& y0, int& x1, int& y1) {
  if (x0 < cv.x0) x0 = cv.x0;
  if (y0 < cv.y0) y0 = cv.y0;
  if (x1 > cv.x0 + cv.w) x1 = cv.x0 + cv.w;
  if (y1 > cv.y0 + cv.h) y1 = cv.y0 + cv.h;
  return x0 < x1 && y0 < y1;
}

// float -> int for values that may be far outside the int range (NaN -> lo)
GX_INLINE int gxClampToInt(float v, int lo, int hi) {
  if (!(v > (float)lo)) return lo;
  if (v >= (float)hi) return hi;
  return (int)v;
}

// floor / ceil of a coordinate as int, limited to +-GX_COORD_LIM (NaN gives
// the lower limit). Bounding boxes built from these are clipped to the band
// right away, so the limit never shows; it only keeps wild inputs (NaN,
// infinity, 1e30) away from the float -> int conversion.
#define GX_COORD_LIM 30000
GX_INLINE int gxFloorI(float v) { return gxClampToInt(floorf(v), -GX_COORD_LIM, GX_COORD_LIM); }
GX_INLINE int gxCeilI(float v) { return gxClampToInt(ceilf(v), -GX_COORD_LIM, GX_COORD_LIM); }

// Several inner loops need (int)expr where expr holds a division by a
// per-call constant. They evaluate expr with the reciprocal instead (off by
// well under 1e-3) and only repeat it with the real division when the cheap
// value is too close to an integer for the truncation to be certain.
// v must be >= 0; anything that is not a small number (NaN included) is
// passed on to the exact evaluation.
GX_INLINE bool gxTruncIsSafe(float v, int& out) {
  if (!(v < 65536.f)) return false;
  const int i = (int)v;
  const float f = v - (float)i;
  out = i;
  return f > 1e-3f && f < 0.999f;
}

// -----------------------------------------------------------------------------
// Output: RGB888 band -> dithered RGB565 -> display
// -----------------------------------------------------------------------------
typedef void (*GxPushFn)(int x, int y, int w, int h, const uint16_t* rgb565);
static GxPushFn g_gxPush = NULL;
static inline void gxSetPushFn(GxPushFn fn) { g_gxPush = fn; }

static const uint8_t kGxBayer4[16] = {0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5};

GX_INLINE uint16_t gxTo565(GxRGB c, int x, int y) {
  int d = kGxBayer4[((y & 3) << 2) | (x & 3)];  // 0..15
  int r = (gxR(c) + (d >> 1)) >> 3;              // +0..7 before /8
  int g = (gxG(c) + (d >> 2)) >> 2;              // +0..3 before /4
  int b = (gxB(c) + (d >> 1)) >> 3;
  if (r > 31) r = 31;
  if (g > 63) g = 63;
  if (b > 31) b = 31;
  return (uint16_t)((r << 11) | (g << 5) | b);
}

// RGB565 -> RGB888 with the low bits cleared. gxTo565() of the result gives
// the input back for every dither phase (the dither adds at most 7 / 3).
GX_INLINE GxRGB gxFrom565(uint16_t v) {
  return (GxRGB)((((uint32_t)v & 0xF800u) << 8) | (((uint32_t)v & 0x07E0u) << 5) | (((uint32_t)v & 0x001Fu) << 3));
}

// Converts the band in place (uint16 written over the uint32 buffer: index i
// as uint16 lives at byte 2i, which is never ahead of the uint32 being read at
// byte 4i) and hands it to the push callback.
// Same result as gxTo565() per pixel: the dither value of the four columns is
// added to red+blue and to green as packed words, a field that overflows its
// 8 bits is set to 255 (which is what the clamps to 31 / 63 amount to).
#if defined(__GNUC__) || defined(__clang__)
typedef uint16_t __attribute__((__may_alias__)) GxOut565;  // may overlay the uint32 band buffer
#else
typedef uint16_t GxOut565;
#endif
static inline void gxPresent(GxCanvas& cv) {
  GxOut565* out = (GxOut565*)cv.px;
  const GxRGB* in = cv.px;
  for (int y = 0; y < cv.h; y++) {
    uint32_t addRB[4], addG[4];
    for (int i = 0; i < 4; i++) {
      const uint32_t d = kGxBayer4[(((cv.y0 + y) & 3) << 2) | ((cv.x0 + i) & 3)];
      addRB[i] = ((d >> 1) << 16) | (d >> 1);
      addG[i] = (d >> 2) << 8;
    }
    for (int x = 0; x < cv.w; x++) {
      const uint32_t c = *in++;
      uint32_t rb = (c & 0xFF00FFu) + addRB[x & 3];
      uint32_t g = (c & 0x00FF00u) + addG[x & 3];
      if ((rb & 0x01000100u) | (g & 0x00010000u)) {  // rare: a channel within 7 (3) of 255
        const uint32_t ov = rb & 0x01000100u;
        rb |= ov - (ov >> 8);
        if (g & 0x00010000u) g = 0x00FF00u;
      }
      *out++ = (uint16_t)(((rb >> 8) & 0xF800u) | ((g >> 5) & 0x07E0u) | ((rb >> 3) & 0x001Fu));
    }
  }
  if (g_gxPush) g_gxPush(cv.x0, cv.y0, cv.w, cv.h, (const uint16_t*)cv.px);
}

// -----------------------------------------------------------------------------
// Memory hooks
//   large: full background caches (device: PSRAM only, may return NULL)
//   scratch: band buffer and the compact background caches (device: internal
//            RAM, may return NULL as well)
// -----------------------------------------------------------------------------
typedef void* (*GxAllocFn)(size_t bytes);
static GxAllocFn g_gxAllocLarge = NULL;
static GxAllocFn g_gxAllocScratch = NULL;
static inline void gxSetAllocFn(GxAllocFn large, GxAllocFn scratch) {
  g_gxAllocLarge = large;
  g_gxAllocScratch = scratch;
}
static inline void* gxAllocLarge(size_t bytes) { return g_gxAllocLarge ? g_gxAllocLarge(bytes) : malloc(bytes); }
static inline void* gxAllocScratch(size_t bytes) { return g_gxAllocScratch ? g_gxAllocScratch(bytes) : malloc(bytes); }

// -----------------------------------------------------------------------------
// Deep-space background (procedural, deterministic)
//   - layered nebula + dusty galactic band with a dark rift + star field
//   - "smooth" variant (no stars / fine dust) is used under frosted glass
// -----------------------------------------------------------------------------
static inline uint32_t gxHash(uint32_t x) {
  x ^= x >> 16;
  x *= 0x7feb352dU;
  x ^= x >> 15;
  x *= 0x846ca68bU;
  x ^= x >> 16;
  return x;
}
static inline uint32_t gxHash2(int x, int y) {
  return gxHash(((uint32_t)x * 0x8da6b343U) ^ ((uint32_t)y * 0xd8163841U) ^ 0x9E3779B9U);
}
static inline float gxHashF(int x, int y) { return (float)(gxHash2(x, y) & 0xFFFF) * (1.0f / 65535.0f); }

static inline float gxValueNoise(float x, float y) {
  int xi = (int)floorf(x), yi = (int)floorf(y);
  float tx = x - (float)xi, ty = y - (float)yi;
  tx = tx * tx * (3.f - 2.f * tx);
  ty = ty * ty * (3.f - 2.f * ty);
  float a = gxHashF(xi, yi), b = gxHashF(xi + 1, yi);
  float c = gxHashF(xi, yi + 1), d = gxHashF(xi + 1, yi + 1);
  float ab = a + (b - a) * tx, cd = c + (d - c) * tx;
  return ab + (cd - ab) * ty;
}

struct GxNebula {
  float cx, cy, rad;
  float r, g, b, k;
};

static const GxNebula kGxNebula[] = {
    {30.f, 10.f, 175.f, 92.f, 52.f, 178.f, 0.34f},    // violet (top-left)
    {305.f, 165.f, 160.f, 0.f, 118.f, 158.f, 0.30f},  // deep teal (bottom-right)
    {250.f, -5.f, 120.f, 160.f, 42.f, 128.f, 0.20f},  // magenta (top-right)
    {120.f, 190.f, 120.f, 40.f, 60.f, 150.f, 0.18f},  // indigo (bottom)
};

static inline void gxSpaceSmoothF(float fx, float fy, float& r, float& g, float& b) {
  // base: diagonal gradient, near-black navy
  float t = gxClampf(fx * (0.35f / (float)GX_SCREEN_W) + fy * (0.65f / (float)GX_SCREEN_H), 0.f, 1.f);
  r = 9.f + (3.f - 9.f) * t;
  g = 10.f + (4.f - 10.f) * t;
  b = 26.f + (13.f - 26.f) * t;
  for (unsigned i = 0; i < sizeof(kGxNebula) / sizeof(kGxNebula[0]); i++) {
    const GxNebula& n = kGxNebula[i];
    float dx = fx - n.cx, dy = fy - n.cy;
    float d2 = (dx * dx + dy * dy) / (n.rad * n.rad);
    if (d2 < 1.f) {
      float f = 1.f - d2;
      f = f * f * n.k;
      r += n.r * f;
      g += n.g * f;
      b += n.b * f;
    }
  }
  // galactic band: line from (-20,150) to (340,15)
  const float lx = 360.f, ly = -135.f;
  const float invLen = 1.0f / 384.5f;  // 1/sqrt(360^2+135^2)
  float dist = ((fx + 20.f) * ly - (fy - 150.f) * lx) * invLen;  // perpendicular distance
  float w = 26.f;
  float q = dist / w;
  float band = 1.f / ((1.f + q * q) * (1.f + q * q));
  float n1 = gxValueNoise(fx * (1.f / 26.f), fy * (1.f / 26.f));
  float glow = band * (0.55f + 0.45f * n1);
  r += 62.f * glow * 0.42f;
  g += 54.f * glow * 0.42f;
  b += 96.f * glow * 0.42f;
}

// Star layer on top of the smooth layer: fine dust, dark rift, star field
static inline void gxSpaceStarsF(int x, int y, float fx, float fy, float& r, float& g, float& b) {
  // fine dust + dark rift inside the band
  const float lx = 360.f, ly = -135.f;
  float dist = ((fx + 20.f) * ly - (fy - 150.f) * lx) * (1.0f / 384.5f);
  float q = dist / 30.f;
  float band = 1.f / (1.f + q * q * q * q);
  if (band > 0.02f) {
    float n2 = gxValueNoise(fx * (1.f / 7.f), fy * (1.f / 7.f));
    float n3 = 0.65f * gxValueNoise(fx * (1.f / 22.f) + 11.3f, fy * (1.f / 9.f) - 4.1f) +
               0.35f * gxValueNoise(fx * (1.f / 9.f) - 3.7f, fy * (1.f / 5.f) + 8.2f);
    float dust = band * (n2 * 0.6f + 0.2f);
    r += 26.f * dust;
    g += 24.f * dust;
    b += 40.f * dust;
    float rift = band * gxSmooth01((n3 - 0.5f) * 2.2f) * 0.32f;  // soft dark dust lanes
    r *= 1.f - rift;
    g *= 1.f - rift;
    b *= 1.f - rift;
    // faint unresolved stars in the band
    // (hash arguments in unsigned arithmetic: same bits, and defined for any coordinate)
    float sp = gxHashF((int)((uint32_t)x * 3u + 7u), (int)((uint32_t)y * 5u + 3u));
    if (sp > 0.985f) {
      float k = (sp - 0.985f) * 66.f * band * 70.f;
      r += k;
      g += k;
      b += k * 1.1f;
    }
  }
  // resolved stars: one candidate per 10x10 cell, AA with soft core
  const int C = 10;
  int cx0 = x / C, cy0 = y / C;
  for (int j = -1; j <= 1; j++) {
    for (int i = -1; i <= 1; i++) {
      int cx = cx0 + i, cy = cy0 + j;
      uint32_t h = gxHash2((int)((uint32_t)cx * 7919u + 13u), (int)((uint32_t)cy * 104729u + 7u));
      if ((h & 0xFF) >= 96) continue;  // ~37% of cells hold a star
      float sx = (float)cx * (float)C + 1.5f + (float)((h >> 8) & 0xFF) * (7.0f / 255.f);
      float sy = (float)cy * (float)C + 1.5f + (float)((h >> 16) & 0xFF) * (7.0f / 255.f);
      float mag = (float)((h >> 24) & 0xFF) * (1.0f / 255.f);
      float bri = mag * mag * mag;  // mostly faint, few bright
      float rad = 0.55f + 1.05f * bri;
      float dx = fx - sx, dy = fy - sy;
      float d2 = dx * dx + dy * dy;
      float k = 0.f;
      float lim = (rad + 1.2f) * (rad + 1.2f);
      if (d2 < lim) {
        float u = d2 / (rad * rad);
        k = 1.f / ((1.f + 2.2f * u) * (1.f + 2.2f * u));
      }
      if (bri > 0.62f) {  // diffraction spikes on the brightest stars
        float ax = fabsf(dx), ay = fabsf(dy);
        float L = 3.5f + 3.f * bri;
        if (ay < 0.8f && ax < L) k += (1.f - ax / L) * (1.f - ay / 0.8f) * 0.45f;
        if (ax < 0.8f && ay < L) k += (1.f - ay / L) * (1.f - ax / 0.8f) * 0.45f;
      }
      if (k <= 0.f) continue;
      float lum = (35.f + 220.f * bri) * k;
      float tr = 1.f, tg = 1.f, tb = 1.f;
      switch ((h >> 4) & 3) {
        case 1: tr = 0.78f; tg = 0.86f; tb = 1.0f; break;  // blue-white
        case 2: tr = 1.0f; tg = 0.90f; tb = 0.76f; break;  // warm
        case 3: tr = 0.82f; tg = 0.96f; tb = 1.0f; break;  // cyan-white
        default: break;
      }
      r += lum * tr;
      g += lum * tg;
      b += lum * tb;
    }
  }
}

static inline GxRGB gxSpacePack(float r, float g, float b) {
  int ir = (int)(r + 0.5f), ig = (int)(g + 0.5f), ib = (int)(b + 0.5f);
  return GX_RGB(gxClampi(ir, 0, 255), gxClampi(ig, 0, 255), gxClampi(ib, 0, 255));
}

static inline GxRGB gxSpaceAt(int x, int y, bool stars) {
  float fx = (float)x + 0.5f, fy = (float)y + 0.5f;
  float r, g, b;
  gxSpaceSmoothF(fx, fy, r, g, b);
  if (stars) gxSpaceStarsF(x, y, fx, fy, r, g, b);
  return gxSpacePack(r, g, b);
}

// Both layers of one pixel; the smooth part they share is evaluated once.
static inline void gxSpaceBoth(int x, int y, GxRGB& starsOut, GxRGB& smoothOut) {
  float fx = (float)x + 0.5f, fy = (float)y + 0.5f;
  float r, g, b;
  gxSpaceSmoothF(fx, fy, r, g, b);
  smoothOut = gxSpacePack(r, g, b);
  gxSpaceStarsF(x, y, fx, fy, r, g, b);
  starsOut = gxSpacePack(r, g, b);
}

// -----------------------------------------------------------------------------
// Background caches. Every layer is looked up in this order:
//   1. full RGB888 copy (2 x 217 KB, gxAllocLarge -> PSRAM on the device)
//   2. compact copy in internal RAM (gxAllocScratch), 150 KB for both layers:
//        stars : full resolution RGB565, already dithered for its screen
//                position (W*H*2 = 108.8 KB). Expanded with gxFrom565() it
//                passes gxPresent() unchanged, so the bare background is
//                exactly what the full cache shows.
//        smooth: RGB888 at half resolution, one node per even pixel plus a
//                closing row / column ((W/2+1)*(H/2+1)*3 = 41.5 KB), bilinear
//                in between. The layer is a slow gradient, so this is within
//                +-1 of the full copy. (Not RGB565: it shows through 92 % of
//                every card and would band.)
//   3. evaluated per pixel (slow: several hundred float operations)
// The layers fall back independently of each other.
// -----------------------------------------------------------------------------
#ifndef GX_BG_COMPACT
#define GX_BG_COMPACT 1  // 0: never use the compact (internal RAM) fallback
#endif

#define GX_SMOOTH_NW (GX_SCREEN_W / 2 + 1)
#define GX_SMOOTH_NH (GX_SCREEN_H / 2 + 1)

static GxRGB* g_gxBgStars = NULL;         // full star layer
static GxRGB* g_gxBgSmooth = NULL;        // full smooth layer
static uint16_t* g_gxBgStars565 = NULL;   // compact star layer
static uint8_t* g_gxBgSmoothLo = NULL;    // compact smooth layer (R,G,B bytes per node)

// 2 = both layers fully cached, 1 = both layers cached and at least one of
// them in the compact form, 0 = at least one layer is computed per pixel.
static inline int gxBgCacheMode() {
  if (g_gxBgStars && g_gxBgSmooth) return 2;
  if ((g_gxBgStars || g_gxBgStars565) && (g_gxBgSmooth || g_gxBgSmoothLo)) return 1;
  return 0;
}

// Allocates and fills whatever is still missing. Safe to call again (for
// example after memory has been released elsewhere): layers that are already
// cached are kept as they are, nothing is allocated twice.
static inline void gxBuildSpaceCache() {
  const size_t npx = (size_t)GX_SCREEN_W * GX_SCREEN_H;
  GxRGB* newStars = NULL;
  GxRGB* newSmooth = NULL;
  uint16_t* newStars565 = NULL;
  uint8_t* newSmoothLo = NULL;
  if (!g_gxBgStars && !g_gxBgStars565) {
    newStars = (GxRGB*)gxAllocLarge(npx * sizeof(GxRGB));
#if GX_BG_COMPACT
    if (!newStars) newStars565 = (uint16_t*)gxAllocScratch(npx * sizeof(uint16_t));
#endif
  }
  if (!g_gxBgSmooth && !g_gxBgSmoothLo) {
    newSmooth = (GxRGB*)gxAllocLarge(npx * sizeof(GxRGB));
#if GX_BG_COMPACT
    if (!newSmooth) newSmoothLo = (uint8_t*)gxAllocScratch((size_t)GX_SMOOTH_NW * GX_SMOOTH_NH * 3);
#endif
  }
  // The buffers are published only after they have been filled, so a draw
  // call can never see a half-built layer.
  if (newStars || newStars565 || newSmooth) {
    const bool wantStars = newStars || newStars565;
    size_t i = 0;
    for (int y = 0; y < GX_SCREEN_H; y++) {
      for (int x = 0; x < GX_SCREEN_W; x++, i++) {
        GxRGB st = 0, sm = 0;
        if (wantStars) gxSpaceBoth(x, y, st, sm);
        else sm = gxSpaceAt(x, y, false);
        if (newStars) newStars[i] = st;
        if (newStars565) newStars565[i] = gxTo565(st, x, y);
        if (newSmooth) newSmooth[i] = sm;
      }
    }
  }
  if (newSmoothLo) {
    uint8_t* q = newSmoothLo;
    for (int j = 0; j < GX_SMOOTH_NH; j++) {
      for (int i = 0; i < GX_SMOOTH_NW; i++, q += 3) {
        const GxRGB c = gxSpaceAt(2 * i, 2 * j, false);
        q[0] = (uint8_t)gxR(c);
        q[1] = (uint8_t)gxG(c);
        q[2] = (uint8_t)gxB(c);
      }
    }
  }
  if (newStars) g_gxBgStars = newStars;
  if (newStars565) g_gxBgStars565 = newStars565;
  if (newSmooth) g_gxBgSmooth = newSmooth;
  if (newSmoothLo) g_gxBgSmoothLo = newSmoothLo;
}

// Compact smooth layer between two node rows (n1 == n0 on even screen rows).
// Even x sits on a node column, odd x half way between two of them.
GX_INLINE GxRGB gxSmoothLoAt(const uint8_t* n0, const uint8_t* n1, int x) {
  const uint8_t* a = n0 + 3 * (x >> 1);
  const uint8_t* b = n1 + 3 * (x >> 1);
  if (x & 1) {
    return GX_RGB((a[0] + a[3] + b[0] + b[3] + 2) >> 2, (a[1] + a[4] + b[1] + b[4] + 2) >> 2,
                  (a[2] + a[5] + b[2] + b[5] + 2) >> 2);
  }
  return GX_RGB((a[0] + b[0] + 1) >> 1, (a[1] + b[1] + 1) >> 1, (a[2] + b[2] + 1) >> 1);
}

static inline GxRGB gxBgStars(int x, int y) {
  if (x >= 0 && y >= 0 && x < GX_SCREEN_W && y < GX_SCREEN_H) {
    if (g_gxBgStars) return g_gxBgStars[y * GX_SCREEN_W + x];
    if (g_gxBgStars565) return gxFrom565(g_gxBgStars565[y * GX_SCREEN_W + x]);
  }
  return gxSpaceAt(x, y, true);
}
static inline GxRGB gxBgSmooth(int x, int y) {
  if (x >= 0 && y >= 0 && x < GX_SCREEN_W && y < GX_SCREEN_H) {
    if (g_gxBgSmooth) return g_gxBgSmooth[y * GX_SCREEN_W + x];
    if (g_gxBgSmoothLo) {
      const uint8_t* n0 = g_gxBgSmoothLo + (size_t)(y >> 1) * (GX_SMOOTH_NW * 3);
      return gxSmoothLoAt(n0, (y & 1) ? n0 + GX_SMOOTH_NW * 3 : n0, x);
    }
  }
  return gxSpaceAt(x, y, false);
}

// One screen row of the smooth layer, set up once and then read per pixel.
// Only for rows / columns that are on the screen.
struct GxSmoothRow {
  const GxRGB* full;  // row of the full cache, or NULL
  const uint8_t* n0;  // node rows of the compact cache, or NULL
  const uint8_t* n1;
  int y;
};
GX_INLINE void gxSmoothRowBegin(GxSmoothRow& s, int y) {
  s.y = y;
  s.full = g_gxBgSmooth ? g_gxBgSmooth + (size_t)y * GX_SCREEN_W : NULL;
  s.n0 = s.n1 = NULL;
  if (!s.full && g_gxBgSmoothLo) {
    s.n0 = g_gxBgSmoothLo + (size_t)(y >> 1) * (GX_SMOOTH_NW * 3);
    s.n1 = (y & 1) ? s.n0 + GX_SMOOTH_NW * 3 : s.n0;
  }
}
GX_INLINE GxRGB gxSmoothRowAt(const GxSmoothRow& s, int x) {
  if (s.full) return s.full[x];
  if (s.n0) return gxSmoothLoAt(s.n0, s.n1, x);
  return gxSpaceAt(x, s.y, false);
}

static inline void gxFillSpace(GxCanvas& cv) {
  const bool colsOnScreen = cv.x0 >= 0 && cv.x0 + cv.w <= GX_SCREEN_W;
  for (int y = 0; y < cv.h; y++) {
    const int sy = cv.y0 + y;
    GxRGB* dst = &cv.px[y * cv.w];
    if (colsOnScreen && sy >= 0 && sy < GX_SCREEN_H) {
      if (g_gxBgStars) {
        memcpy(dst, &g_gxBgStars[sy * GX_SCREEN_W + cv.x0], (size_t)cv.w * sizeof(GxRGB));
        continue;
      }
      if (g_gxBgStars565) {
        const uint16_t* src = &g_gxBgStars565[sy * GX_SCREEN_W + cv.x0];
        for (int x = 0; x < cv.w; x++) dst[x] = gxFrom565(src[x]);
        continue;
      }
    }
    for (int x = 0; x < cv.w; x++) dst[x] = gxBgStars(cv.x0 + x, sy);
  }
}

// -----------------------------------------------------------------------------
// Signed distance helpers
// -----------------------------------------------------------------------------
// Rounded rectangle SDF (negative inside). (px,py) = pixel centre.
static inline float gxSdRoundRect(float px, float py, float x, float y, float w, float h, float rad) {
  float cx = x + w * 0.5f, cy = y + h * 0.5f;
  float qx = fabsf(px - cx) - (w * 0.5f - rad);
  float qy = fabsf(py - cy) - (h * 0.5f - rad);
  float ox = qx > 0.f ? qx : 0.f, oy = qy > 0.f ? qy : 0.f;
  float outside = sqrtf(ox * ox + oy * oy);
  float inside = (qx > qy ? qx : qy);
  if (inside > 0.f) inside = 0.f;
  return outside + inside - rad;
}

// Distance from point to segment
static inline float gxSdSegment(float px, float py, float ax, float ay, float bx, float by) {
  float pax = px - ax, pay = py - ay, bax = bx - ax, bay = by - ay;
  float den = bax * bax + bay * bay;
  float h = den > 1e-6f ? gxClampf((pax * bax + pay * bay) / den, 0.f, 1.f) : 0.f;
  float dx = pax - bax * h, dy = pay - bay * h;
  return sqrtf(dx * dx + dy * dy);
}

// -----------------------------------------------------------------------------
// Cache for alpha values that fall off with distance.
//
// Glows compute alpha = (int)(f(distance)) where f never increases with the
// distance, and so (every step being monotonic in float arithmetic as well)
// the integer alpha never increases with the squared distance d2. Two squared
// distances that are known to give the same alpha therefore bracket a whole
// range with that alpha. The table keeps one such range per alpha value: a
// pixel inside a known range needs no sqrtf / division at all, any other
// pixel is evaluated with the real formula by the caller and widens a range.
// The result is exactly the formula's for every pixel.
// -----------------------------------------------------------------------------
#define GX_STEP_LEVELS 64  // alpha values 0..63 can be cached; above that the formula is used directly

struct GxStepTab {
  int last, top;  // alpha of the previous pixel, largest possible alpha
  float lo[GX_STEP_LEVELS], hi[GX_STEP_LEVELS];
};

// top = alpha at distance 0 (the largest value the formula can give), < GX_STEP_LEVELS
static inline void gxStepInit(GxStepTab& t, int top) {
  t.last = 0;
  t.top = top;
  for (int i = 0; i <= top; i++) {
    t.lo[i] = 3.0e38f;  // empty range
    t.hi[i] = -1.f;
  }
}

// d2 is not in the range of the previous pixel's alpha: try the neighbours
GX_NOINLINE bool gxStepWalk(GxStepTab& t, float d2, int& out) {
  int k = t.last;
  if (d2 > t.hi[k]) {  // further out than the previous pixel: same or smaller alpha
    while (k > 0 && d2 >= t.lo[k - 1]) {
      k--;
      if (d2 <= t.hi[k]) {
        t.last = out = k;
        return true;
      }
    }
  } else {  // closer in: same or larger alpha
    while (k < t.top && d2 <= t.hi[k + 1]) {
      k++;
      if (d2 >= t.lo[k]) {
        t.last = out = k;
        return true;
      }
    }
  }
  return false;
}

GX_INLINE bool gxStepFind(GxStepTab& t, float d2, int& out) {
  const int k = t.last;
  if (d2 >= t.lo[k] && d2 <= t.hi[k]) {
    out = k;
    return true;
  }
  return gxStepWalk(t, d2, out);
}

// The formula gave alpha k for d2
GX_NOINLINE void gxStepLearn(GxStepTab& t, float d2, int k) {
  if (k < 0 || k > t.top) return;
  if (d2 < t.lo[k]) t.lo[k] = d2;
  if (d2 > t.hi[k]) t.hi[k] = d2;
  if (k == 0) t.hi[0] = 3.0e38f;  // everything further out is 0 as well
  if (k == t.top) t.lo[k] = 0.f;  // everything closer in has the largest alpha as well
  t.last = k;
}

// Radial falloff (1 - d/rad)^2 * a, 0 from rad on (gxGlow, accent glow of the cards)
GX_INLINE int gxFalloffExact(float d2, float rad, float fa) {
  const float d = sqrtf(d2) / rad;
  if (!(d < 1.f)) return 0;
  return (int)((1.f - d) * (1.f - d) * fa);
}
GX_INLINE int gxFalloffLevel(GxStepTab& t, float d2, float rad, float fa) {
  int k;
  if (gxStepFind(t, d2, k)) return k;
  k = gxFalloffExact(d2, rad, fa);
  gxStepLearn(t, d2, k);
  return k;
}

// -----------------------------------------------------------------------------
// Shapes
// -----------------------------------------------------------------------------
static inline void gxDisc(GxCanvas& cv, float cx, float cy, float rad, GxRGB c, int a, bool additive = false) {
  if (a <= 0) return;  // every pixel would get alpha 0
  a = gxAlphaIn(a);
  int x0 = gxFloorI(cx - rad - 1.f), y0 = gxFloorI(cy - rad - 1.f);
  int x1 = gxCeilI(cx + rad + 1.f), y1 = gxCeilI(cy + rad + 1.f);
  if (!gxClip(cv, x0, y0, x1, y1)) return;
  // Squared radii beyond / within which the coverage is certainly 0 / 1
  // (0.002 px of slack, far more than the rounding of the exact formula).
  const float ro = rad + 0.502f, ri = rad - 0.502f;
  if (!(ro > 0.f)) return;
  const float ro2 = ro * ro, ri2 = ri > 0.f ? ri * ri : -1.f;
  for (int y = y0; y < y1; y++) {
    const float dy = (float)y + 0.5f - cy;
    GxRGB* p = gxPx(cv, x0, y);
    for (int x = x0; x < x1; x++, p++) {
      const float dx = (float)x + 0.5f - cx;
      const float d2 = dx * dx + dy * dy;
      if (d2 >= ro2) continue;
      int aa = a;
      if (!(d2 <= ri2)) aa = gxCovA(0.5f - (sqrtf(d2) - rad), a);
      if (additive) gxAddAt(p, c, aa); else gxBlendAt(p, c, aa);
    }
  }
}

// Soft radial glow (additive), falloff (1-d/r)^2
static inline void gxGlow(GxCanvas& cv, float cx, float cy, float rad, GxRGB c, int a) {
  if (a <= 0 || !(rad > 0.f)) return;
  a = gxAlphaIn(a);
  int x0 = gxFloorI(cx - rad), y0 = gxFloorI(cy - rad);
  int x1 = gxCeilI(cx + rad), y1 = gxCeilI(cy + rad);
  if (!gxClip(cv, x0, y0, x1, y1)) return;
  // The alpha is 0 as soon as (1-d)^2 * a < 1: only the inner part of the
  // disc has any effect. lim leaves some slack; pixels in the slack go
  // through the formula and come out as 0.
  const float fa = (float)a;
  const float lim = rad * (1.f - 1.f / sqrtf(fa)) * 1.0002f + 0.002f;
  const float lim2 = lim * lim;
  const float inv = 1.f / rad;
  const bool useTable = a < GX_STEP_LEVELS && (x1 - x0) * (y1 - y0) >= 1024;
  const bool quick = a <= 1024;  // error bound of the reciprocal shortcut grows with a
  GxStepTab tab;
  if (useTable) gxStepInit(tab, a);
  for (int y = y0; y < y1; y++) {
    const float dy = (float)y + 0.5f - cy;
    GxRGB* p = gxPx(cv, x0, y);
    for (int x = x0; x < x1; x++, p++) {
      const float dx = (float)x + 0.5f - cx;
      const float d2 = dx * dx + dy * dy;
      if (d2 > lim2) continue;
      int aa = 0;
      if (useTable) {
        aa = gxFalloffLevel(tab, d2, rad, fa);
      } else {
        const float s = sqrtf(d2);
        const float dq = s * inv;  // quick d
        if (!(quick && dq < 0.9999f && gxTruncIsSafe((1.f - dq) * (1.f - dq) * fa, aa))) {
          const float d = s / rad;
          if (!(d < 1.f)) continue;
          aa = (int)((1.f - d) * (1.f - d) * fa);
        }
      }
      gxAddAt(p, c, aa);
    }
  }
}

// Thick anti-aliased line with round caps
static inline void gxLine(GxCanvas& cv, float ax, float ay, float bx, float by, float width, GxRGB c, int a) {
  if (a <= 0) return;  // every pixel would get alpha 0
  a = gxAlphaIn(a);
  float r = width * 0.5f;
  int x0 = gxFloorI((ax < bx ? ax : bx) - r - 1.f), y0 = gxFloorI((ay < by ? ay : by) - r - 1.f);
  int x1 = gxCeilI((ax > bx ? ax : bx) + r + 1.f), y1 = gxCeilI((ay > by ? ay : by) + r + 1.f);
  if (!gxClip(cv, x0, y0, x1, y1)) return;
  // Distances beyond / within which the coverage is certainly 0 / 1
  const float ro = r + 0.502f, ri = r - 0.502f;
  if (!(ro > 0.f)) return;
  const float ro2 = ro * ro, ri2 = ri > 0.f ? ri * ri : -1.f;
  // Same arithmetic as gxSdSegment(), minus the work whose outcome is known
  const float bax = bx - ax, bay = by - ay;
  const float den = bax * bax + bay * bay;
  const bool isSeg = den > 1e-6f;
  const float far2 = ro2 * den * 1.001f;  // (distance to the endless line)^2 * den beyond which nothing is drawn
  for (int y = y0; y < y1; y++) {
    const float pay = (float)y + 0.5f - ay;
    GxRGB* p = gxPx(cv, x0, y);
    for (int x = x0; x < x1; x++, p++) {
      const float pax = (float)x + 0.5f - ax;
      float h = 0.f;
      if (isSeg) {
        const float cr = pax * bay - pay * bax;
        if (cr * cr >= far2) continue;
        const float num = pax * bax + pay * bay;
        // the quotient is only needed beside the segment; before / after it
        // the clamp would give 0 / 1 anyway
        h = num <= 0.f ? 0.f : (num >= den ? 1.f : num / den);
      }
      const float dx = pax - bax * h, dy = pay - bay * h;
      const float d2 = dx * dx + dy * dy;
      if (d2 >= ro2) continue;
      int aa = a;
      if (!(d2 <= ri2)) aa = gxCovA(0.5f - (sqrtf(d2) - r), a);
      gxBlendAt(p, c, aa);
    }
  }
}

// Anti-aliased filled triangle (any winding)
static inline void gxTriangle(GxCanvas& cv, float ax, float ay, float bx, float by, float cx, float cy, GxRGB c, int a) {
  if (a <= 0) return;  // every pixel would get alpha 0
  a = gxAlphaIn(a);
  float area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
  if (!(fabsf(area) >= 1e-4f)) return;
  if (area < 0.f) {  // make counter-clockwise in screen space
    float tx = bx, ty = by;
    bx = cx; by = cy; cx = tx; cy = ty;
  }
  int x0 = gxFloorI(fminf(ax, fminf(bx, cx)) - 1.f), y0 = gxFloorI(fminf(ay, fminf(by, cy)) - 1.f);
  int x1 = gxCeilI(fmaxf(ax, fmaxf(bx, cx)) + 1.f), y1 = gxCeilI(fmaxf(ay, fmaxf(by, cy)) + 1.f);
  if (!gxClip(cv, x0, y0, x1, y1)) return;
  const float P[3][2] = {{ax, ay}, {bx, by}, {cx, cy}};
  // Edge vectors and lengths do not depend on the pixel. il = 1/len is only
  // used to sort pixels into "certainly outside", "certainly inside" and
  // "near an edge"; the last group gets the exact division.
  float ex[3], ey[3], len[3], il[3];
  for (int e = 0; e < 3; e++) {
    ex[e] = P[(e + 1) % 3][0] - P[e][0];
    ey[e] = P[(e + 1) % 3][1] - P[e][1];
    len[e] = sqrtf(ex[e] * ex[e] + ey[e] * ey[e]);
    il[e] = 1.f / len[e];
  }
  for (int y = y0; y < y1; y++) {
    const float py = (float)y + 0.5f;
    GxRGB* p = gxPx(cv, x0, y);
    for (int x = x0; x < x1; x++, p++) {
      const float px = (float)x + 0.5f;
      float n[3];
      float q = -1e9f;  // quick estimate of the largest edge distance
      for (int e = 0; e < 3; e++) {
        n[e] = (px - P[e][0]) * ey[e] - (py - P[e][1]) * ex[e];
        const float t = n[e] * il[e];
        if (t > q) q = t;
      }
      if (q >= 0.51f) continue;  // coverage 0
      int aa = a;                // coverage 1
      if (!(q <= -0.51f)) {
        float dmax = -1e9f;
        for (int e = 0; e < 3; e++) {
          // signed distance to the edge line (negative on the interior side,
          // given the winding normalised above)
          const float d = n[e] / len[e];
          if (d > dmax) dmax = d;
        }
        aa = gxCovA(0.5f - dmax, a);
      }
      gxBlendAt(p, c, aa);
    }
  }
}

// Horizontal dashed / solid hairline
static inline void gxHLine(GxCanvas& cv, int x0, int x1, int y, GxRGB c, int a, int dashOn = 0, int dashOff = 0) {
  if (a <= 0 || y < cv.y0 || y >= cv.y0 + cv.h) return;
  const int period = dashOn > 0 ? dashOn + (dashOff > 0 ? dashOff : 0) : 0;
  const int xs = x0 < cv.x0 ? cv.x0 : x0;
  const int xe = x1 > cv.x0 + cv.w ? cv.x0 + cv.w : x1;
  if (xs >= xe) return;
  if (a > 255) a = 255;
  const uint32_t a256 = gxA256(a);
  GxRGB* p = gxPx(cv, xs, y);
  int ph = period > 0 ? (int)(((int64_t)xs - x0) % period) : 0;  // dash phase of xs (xs >= x0)
  for (int x = xs; x < xe; x++, p++) {
    if (period > 0) {
      const bool on = ph < dashOn;
      if (++ph == period) ph = 0;
      if (!on) continue;
    }
    gxMixPx(p, c, a256);
  }
}

// -----------------------------------------------------------------------------
// Frosted glass card
//   - inside: background is replaced by the star-less "smooth" layer (frost),
//     brightened with a vertical sheen + optional accent glow from a corner
//   - edge: 1 px bevel border, bright on top, dim at the bottom
//
// Per pixel this is: rounded-rectangle distance d -> coverage, frost, sheen,
// accent glow, bevel (|d + 0.75| < 1) and top highlight (|d + 2| < 1).
// More than 3 px inside the outline (d <= -3.5) the coverage is exactly 1 and
// bevel / highlight are off, so the interior of each row is a plain loop of
// integer blends; only the 3 px rim and the corner squares evaluate d, and
// only the corner squares need a square root for it.
// -----------------------------------------------------------------------------
struct GxCardRow {
  // per card
  float ccx, hx, rad;     // SDF: centre x, half width - radius, radius
  float cornerOut2;       // corner squares: squared distance from the corner centre beyond which nothing is drawn
  float cornerIn2;        // ... and within which the pixel is more than 3.5 px inside the outline
  float acx, arad, fA;    // accent glow: centre x, radius, alpha as float
  GxRGB accent;
  GxStepTab* tab;         // accent alpha table, NULL: use the formula
  bool acc;
  // per row
  float qy;               // SDF: |py - centre y| - (half height - radius)
  float vy, sheen, ba, hk, ady2;
};

// Distance of a rim pixel from the outline (same value as gxSdRoundRect).
// Outside the corner squares one of the two axis distances decides alone.
// Inside them the square root is only taken near the outline: everything the
// card does with the distance d has the same outcome for any d >= 0.5
// (nothing is drawn) and for any d <= -3.5 (full coverage, no bevel, no
// highlight), so 1 and -4 stand in for those.
GX_INLINE float gxCardSd(const GxCardRow& k, float px) {
  const float qx = fabsf(px - k.ccx) - k.hx;
  if (qx > 0.f && k.qy > 0.f) {
    const float q2 = qx * qx + k.qy * k.qy;
    if (q2 >= k.cornerOut2) return 1.f;
    if (q2 <= k.cornerIn2) return -4.f;
    return sqrtf(q2) - k.rad;
  }
  return (qx > k.qy ? qx : k.qy) - k.rad;
}

// Everything a rim pixel gets, in the original order
GX_INLINE void gxCardRimPx(const GxCardRow& k, GxRGB* p, float px, float d, float cov, GxRGB sm) {
  // frost: blend toward star-less layer
  gxMixPx(p, sm, (uint32_t)(int)(cov * 235.f));
  // sheen (white veil, stronger at the top)
  gxBlendAt(p, GX_RGB(200, 210, 255), (int)(k.sheen * cov));
  // accent glow
  if (k.acc) {
    const float dx = px - k.acx;
    const float d2 = dx * dx + k.ady2;
    int aa = 0;
    bool known = false;
    if (k.tab) {
      // level at full coverage; with partial coverage the alpha is
      // (int)(g * cov) for some g in [level, level + 1)
      const int lv = gxFalloffLevel(*k.tab, d2, k.arad, k.fA);
      if (cov >= 1.f || lv == 0) {
        aa = lv;
        known = true;
      } else {
        aa = (int)((float)lv * cov);
        known = aa == (int)((float)(lv + 1) * cov);
      }
    }
    if (!known) {
      const float dd = sqrtf(d2) / k.arad;
      aa = dd < 1.f ? (int)((1.f - dd) * (1.f - dd) * k.fA * cov) : 0;
    }
    gxAddAt(p, k.accent, aa);
  }
  // bevel border (1px inside the edge)
  const float s = 1.f - fabsf(d + 0.75f);
  if (s > 0.f) gxBlendAt(p, GX_RGB(205, 215, 255), (int)(k.ba * s * cov));
  // inner top highlight
  if (k.vy < 0.5f) {
    const float s2 = 1.f - fabsf(d + 2.0f);
    if (s2 > 0.f) gxAddAt(p, GX_RGB(120, 130, 200), (int)(22.f * s2 * k.hk));
  }
}

static inline void gxGlassCard(GxCanvas& cv, GxRect r, float rad, GxRGB accent, int accentA) {
  int x0 = r.x - 1, y0 = r.y - 1, x1 = r.x + r.w + 1, y1 = r.y + r.h + 1;
  if (r.w <= 0 || r.h <= 0 || !(rad == rad) || !gxClip(cv, x0, y0, x1, y1)) return;
  accentA = gxAlphaIn(accentA);
  const float fx = (float)r.x, fy = (float)r.y, fw = (float)r.w, fh = (float)r.h;
  const float acy = fy + fh * 1.05f;  // accent glow from bottom-left
  GxStepTab tab;
  GxCardRow k;
  k.ccx = fx + fw * 0.5f;
  k.hx = fw * 0.5f - rad;
  k.rad = rad;
  k.cornerOut2 = rad > -0.5f ? (rad + 0.51f) * (rad + 0.51f) : 0.f;
  k.cornerIn2 = rad > 3.52f ? (rad - 3.51f) * (rad - 3.51f) : -1.f;
  k.acx = fx + fw * 0.12f;
  k.arad = fmaxf(fw, fh) * 0.95f;
  k.fA = (float)accentA;
  k.accent = accent;
  k.acc = accentA > 0;
  k.tab = NULL;
  if (k.acc && accentA < GX_STEP_LEVELS) {
    gxStepInit(tab, accentA);
    k.tab = &tab;
  }
  const float ccy = fy + fh * 0.5f, hy = fh * 0.5f - rad;
  // Interior = at least `rim` px from every side and outside the four corner
  // squares (side cr). There d <= -3.5 (half a pixel of margin on every test).
  const int rim = 3;
  const int cr = rad > 0.f ? (rad < 16000.f ? (int)ceilf(rad) : 16000) : 0;
  const int inC = cr > rim ? cr : rim;
  const bool colsOnScreen = x0 >= 0 && x1 <= GX_SCREEN_W;
  const uint32_t shRB = GX_RGB(200, 210, 255) & 0xFF00FFu, shG = GX_RGB(200, 210, 255) & 0x00FF00u;
  int curK = -1;  // accent level the two addends below belong to
  uint32_t addRB = 0, addG = 0;
  for (int y = y0; y < y1; y++) {
    const float py = (float)y + 0.5f;
    k.vy = (py - fy) / fh;  // 0 top .. 1 bottom
    k.sheen = 20.f - 12.f * gxClampf(k.vy, 0.f, 1.f);
    k.ba = 118.f - 88.f * gxSmooth01(k.vy * 1.3f);
    k.hk = 1.f - k.vy * 2.f;
    k.qy = fabsf(py - ccy) - hy;
    k.ady2 = (py - acy) * (py - acy);
    const bool rowOnScreen = colsOnScreen && y >= 0 && y < GX_SCREEN_H;
    GxSmoothRow sr;
    sr.full = NULL;
    sr.n0 = sr.n1 = NULL;
    sr.y = y;
    if (rowOnScreen) gxSmoothRowBegin(sr, y);
    int ia = x1, ib = x1;  // interior span [ia, ib), empty on rim rows
    if (y >= r.y + rim && y < r.y + r.h - rim) {
      const int inset = (y < r.y + cr || y >= r.y + r.h - cr) ? inC : rim;
      ia = gxClampi(r.x + inset, x0, x1);
      ib = gxClampi(r.x + r.w - inset, ia, x1);
    }
    GxRGB* p = gxPx(cv, x0, y);
    int x = x0;
    for (int part = 0; part < 3; part++) {
      const int xe = part == 0 ? ia : (part == 1 ? ib : x1);
      if (part != 1) {  // rim
        for (; x < xe; x++, p++) {
          const float px = (float)x + 0.5f;
          const float d = gxCardSd(k, px);
          const float cov = gxClampf(0.5f - d, 0.f, 1.f);
          if (cov <= 0.f) continue;
          gxCardRimPx(k, p, px, d, cov, rowOnScreen ? gxSmoothRowAt(sr, x) : gxBgSmooth(x, y));
        }
        continue;
      }
      // interior: coverage 1 -> frost 235/256, sheen (int)sheen, accent level
      const int sa = gxClampi((int)k.sheen, 0, 255);
      const uint32_t s256 = sa > 0 ? gxA256(sa) : 0u, is256 = 256u - s256;
      const uint32_t sRB = shRB * s256, sG = shG * s256;
      for (; x < xe; x++, p++) {
        const GxRGB sm = rowOnScreen ? gxSmoothRowAt(sr, x) : gxBgSmooth(x, y);
        const uint32_t o = *p;
        uint32_t rb = (((o & 0xFF00FFu) * 21u + (sm & 0xFF00FFu) * 235u) >> 8) & 0xFF00FFu;
        uint32_t g = (((o & 0x00FF00u) * 21u + (sm & 0x00FF00u) * 235u) >> 8) & 0x00FF00u;
        rb = ((rb * is256 + sRB) >> 8) & 0xFF00FFu;
        g = ((g * is256 + sG) >> 8) & 0x00FF00u;
        if (k.acc) {
          const float dx = (float)x + 0.5f - k.acx;
          const float d2 = dx * dx + k.ady2;
          const int lv = k.tab ? gxFalloffLevel(tab, d2, k.arad, k.fA) : gxFalloffExact(d2, k.arad, k.fA);
          if (lv > 0) {
            if (lv != curK) {
              curK = lv;
              const uint32_t a256 = gxA256(lv > 255 ? 255 : lv);
              addRB = (((accent & 0xFF00FFu) * a256) >> 8) & 0xFF00FFu;
              addG = (((accent & 0x00FF00u) * a256) >> 8) & 0x00FF00u;
            }
            rb += addRB;
            const uint32_t ov = rb & 0x01000100u;
            rb = (rb | (ov - (ov >> 8))) & 0xFF00FFu;
            g += addG;
            if (g > 0x00FF00u) g = 0x00FF00u;
          }
        }
        *p = rb | g;
      }
    }
  }
}

// -----------------------------------------------------------------------------
// Ring gauge: round-capped arc with gradient, track, soft neon glow and a
// bright "spark" at the value head. Angles in degrees, screen space
// (0 = +x, 90 = down), sweep is clockwise.
// -----------------------------------------------------------------------------
typedef GxRGB (*GxGradFn)(float t);  // must be a pure function of t

// Reference distance to a round-capped arc: one pixel, everything from
// scratch (atan2f + sqrtf, plus two cosf / sinf pairs outside the sweep).
// gxRing produces the same values without doing all of this per pixel.
static inline float gxArcSd(float px, float py, float cx, float cy, float R, float half,
                            float a0, float sweep, float& tOut) {
  float dx = px - cx, dy = py - cy;
  float ang = atan2f(dy, dx) * (180.f / 3.14159265f);
  float rel = ang - a0;
  while (rel < 0.f) rel += 360.f;
  while (rel >= 360.f) rel -= 360.f;
  if (rel <= sweep) {
    tOut = rel;
    float rr = sqrtf(dx * dx + dy * dy);
    return fabsf(rr - R) - half;
  }
  // outside the angular range: nearest end cap
  float e0 = a0 * (3.14159265f / 180.f), e1 = (a0 + sweep) * (3.14159265f / 180.f);
  float x0 = cx + R * cosf(e0), y0 = cy + R * sinf(e0);
  float x1 = cx + R * cosf(e1), y1 = cy + R * sinf(e1);
  float d0 = sqrtf((px - x0) * (px - x0) + (py - y0) * (py - y0));
  float d1 = sqrtf((px - x1) * (px - x1) + (py - y1) * (py - y1));
  if (d0 < d1) {
    tOut = 0.f;
    return d0 - half;
  }
  tOut = sweep;
  return d1 - half;
}

// An angular range [a0, a0 + sweep] seen from the ring centre, prepared so
// that most pixels can be sorted with two cross products instead of atan2f.
struct GxArc {
  float ux0, uy0, ux1, uy1;  // unit vectors of the start / end ray
  float ex, ey;              // centre of the end cap (the start cap is shared)
  float sweep;
  int kind;                  // 0 ask the angle, 1 sweep <= 180, 2 sweep > 180, 3 everything, 4 nothing
};

static inline void gxArcInit(GxArc& s, float cx, float cy, float R, float a0, float sweep, bool quick) {
  const float e0 = a0 * (3.14159265f / 180.f), e1 = (a0 + sweep) * (3.14159265f / 180.f);
  s.ux0 = cosf(e0);
  s.uy0 = sinf(e0);
  s.ux1 = cosf(e1);
  s.uy1 = sinf(e1);
  s.ex = cx + R * s.ux1;
  s.ey = cy + R * s.uy1;
  s.sweep = sweep;
  if (!quick) s.kind = 0;
  else if (sweep >= 360.f) s.kind = 3;
  else if (sweep < 0.f) s.kind = 4;
  else if (sweep <= 180.f) s.kind = 1;
  else s.kind = 2;
}

// 1 = inside the range, 0 = outside, -1 = within tol (pixels) of the line
// through one of the two rays: too close to call, the caller asks atan2f.
GX_INLINE int gxArcSide(const GxArc& s, float dx, float dy, float tol) {
  if (s.kind >= 3) return s.kind == 3 ? 1 : 0;
  if (s.kind == 0) return -1;
  const float c0 = s.ux0 * dy - s.uy0 * dx;  // r * sin(angle - a0)
  const float c1 = s.ux1 * dy - s.uy1 * dx;  // r * sin(angle - a0 - sweep)
  if (!(fabsf(c0) >= tol && fabsf(c1) >= tol)) return -1;
  if (s.kind == 1) return (c0 > 0.f && c1 < 0.f) ? 1 : 0;
  return (c0 < 0.f && c1 > 0.f) ? 0 : 1;
}

static inline void gxRing(GxCanvas& cv, float cx, float cy, float R, float thick, float a0, float sweep,
                          float frac, GxGradFn grad, GxRGB track, int trackA, float glowPx, int glowA) {
  frac = gxClampf(frac, 0.f, 1.f);
  trackA = gxAlphaIn(trackA);
  glowA = gxAlphaIn(glowA);
  // The angle wrap below adds / subtracts 360 until it fits; a huge start
  // angle would take ages (or never get there once 360 is below the float
  // resolution), so anything beyond ten turns is brought into range first.
  if (!(fabsf(a0) <= 3600.f)) a0 = fmodf(a0, 360.f);
  float half = thick * 0.5f;
  float ext = half + glowPx + 2.f;
  int x0 = gxFloorI(cx - R - ext), y0 = gxFloorI(cy - R - ext);
  int x1 = gxCeilI(cx + R + ext), y1 = gxCeilI(cy + R + ext);
  if (!gxClip(cv, x0, y0, x1, y1)) return;
  float vSweep = sweep * frac;
  bool hasValue = vSweep > 0.3f;
  float inner = R - half - glowPx - 1.5f, outer = R + half + glowPx + 1.5f;

  // All the shortcuts below rest on margins of about 0.01 px, which float
  // arithmetic honours easily for any ring that fits a display. For absurd
  // sizes (or NaN) they are switched off and every pixel of the bounding box
  // takes the plain path.
  const bool sane = fabsf(R) + fabsf(half) + fabsf(glowPx) < 20000.f;
  // Start cap (shared by track and value arc), the two end caps and the
  // boundary rays: once per call instead of once per pixel.
  const bool quick = sane && fabsf(a0) <= 720.f && fabsf(sweep) <= 720.f;  // else: always ask the angle
  GxArc tr, va;
  gxArcInit(tr, cx, cy, R, a0, sweep, quick);
  gxArcInit(va, cx, cy, R, a0, vSweep, quick);
  const float sx = cx + R * tr.ux0, sy = cy + R * tr.uy0;
  const GxRGB colStart = hasValue ? grad(0.f / sweep) : 0, colEnd = hasValue ? grad(vSweep / sweep) : 0;

  // How far outside the stroke (distance to the centre line minus the half
  // thickness) a pixel can be and still receive something. Track: the
  // coverage ends at 0.5. Value arc: 0.5 as well, or where the glow alpha
  // (1 - d/glowPx)^2 * glowA drops below 1. Both limits carry some slack, so
  // rounding cannot matter; the exact tests follow further down.
  const float tLim = 0.51f;
  float vLim = 0.51f;
  if (glowA > 0 && glowPx > 0.f) {
    const float gl = glowPx * (1.f - 1.f / sqrtf((float)glowA)) * 1.0002f + 0.01f;
    if (gl > vLim) vLim = gl;
  }
  const float reach = (hasValue && vLim > tLim) ? vLim : tLim;
  // A pixel is never closer to a cap centre (which lies on the centre line)
  // than to the centre line itself, so the same limits hold for the caps.
  const float capT2 = (half + tLim + 0.01f) * (half + tLim + 0.01f);
  const float capV2 = (half + vLim + 0.01f) * (half + vLim + 0.01f);

  // Squared radii that sort the pixels before any square root is taken:
  //   outside [rLo, rHi]      nothing can be drawn
  //   outside [tLo, tHi]      no track; the value arc and its glow only
  //   inside  [coreLo, coreHi] more than half a pixel inside the stroke: full
  //                            coverage, the distance itself is not needed
  float rHi = R + half + reach, rLo = R - half - reach;
  if (rHi > outer) rHi = outer;
  if (rLo < inner) rLo = inner;
  const float spanHi = rHi + 1.f, spanLo = rLo - 1.f;  // row spans, 1 px slack
  const float rHi2 = !sane ? 3.0e38f : (rHi + 0.01f) * (rHi + 0.01f);
  const float rLo2 = (sane && rLo > 0.01f) ? (rLo - 0.01f) * (rLo - 0.01f) : -1.f;
  const float tHi = R + half + tLim + 0.01f, tLo = R - half - tLim - 0.01f;
  const float tHi2 = !sane ? 3.0e38f : (tHi > 0.f ? tHi * tHi : 0.f);
  const float tLo2 = (sane && tLo > 0.f) ? tLo * tLo : -1.f;
  // The core shortcut stands for "distance <= -0.51": needs a stroke that
  // has such pixels, glowPx >= 0 (so that inner / outer and the glow test
  // cannot cut into it) and radii that are not within rounding of R.
  const bool coreOk = sane && half > 0.8f && glowPx >= 0.f && R - half > 0.f;
  const float coreLo = R - half + 0.51f, coreHi = R + half - 0.51f;
  const float coreLo2 = coreOk ? coreLo * coreLo : 1.f, coreHi2 = coreOk ? coreHi * coreHi : 0.f;
  const float R2 = R * R, coreEps = 0.01f * (R > 1.f ? R : 1.f);  // |r2 - R^2| > coreEps: at least 0.004 px off the centre line
  const float tol = 0.02f + (rHi > 0.f ? rHi : 0.f) * 2e-4f;       // cross products closer to 0 than this are not trusted
  const float invGlow = glowPx > 0.f ? 1.f / glowPx : 0.f, fGlowA = (float)glowA;
  const bool glowQuick = glowA <= 1024;

  for (int y = y0; y < y1; y++) {
    const float py = (float)y + 0.5f, dy = py - cy;
    const float dy2 = dy * dy;
    int xa = x0, xb = x1;
    int ha = xb, hb = xb;  // hole [ha, hb) in the middle of the span
    if (sane) {
      // columns of this row that lie in the annulus (conservative, no floorf /
      // ceilf: truncation and one more pixel on the safe side)
      if (!(spanHi > 0.f)) break;  // no radius is within reach: nothing to draw at all
      if (!(dy2 < spanHi * spanHi)) continue;
      const float wo = sqrtf(spanHi * spanHi - dy2);
      xa = gxClampToInt(cx - wo - 1.f, x0, x1);
      xb = gxClampToInt(cx + wo + 2.f, xa, x1);
      ha = hb = xb;
      if (spanLo > 0.f && dy2 < spanLo * spanLo) {
        const float wi = sqrtf(spanLo * spanLo - dy2);
        ha = gxClampToInt(cx - wi + 2.f, xa, xb);
        hb = gxClampToInt(cx + wi - 1.f, ha, xb);
      }
    }
    for (int part = 0; part < 2; part++) {
      const int xs = part == 0 ? xa : hb, xe = part == 0 ? ha : xb;
      GxRGB* p = gxPx(cv, xs, y);
      for (int x = xs; x < xe; x++, p++) {
        const float px = (float)x + 0.5f, dx = px - cx;
        const float r2 = dx * dx + dy2;
        if (r2 > rHi2 || r2 < rLo2) continue;
        float dR;            // distance to the stroke for a pixel inside the angular range
        bool wantT, wantV;
        int sideV = -2;      // value arc: 1 inside the range, 0 outside, -1 too close to call, -2 not looked at
        if (r2 > coreLo2 && r2 < coreHi2 && fabsf(r2 - R2) > coreEps) {
          dR = -0.75f;  // stands for any distance in (-half, -0.51]: all tests below come out the same
          wantT = true;
          wantV = hasValue;
        } else {
          if (r2 > tHi2 || r2 < tLo2) {  // off the track: is the value arc near?
            if (!hasValue) continue;
            sideV = gxArcSide(va, dx, dy, tol);
            if (sideV == 0) {
              const float q0 = (px - sx) * (px - sx) + (py - sy) * (py - sy);
              const float q1 = (px - va.ex) * (px - va.ex) + (py - va.ey) * (py - va.ey);
              if (q0 >= capV2 && q1 >= capV2) continue;
            }
          }
          const float rr = sqrtf(r2);
          if (rr < inner || rr > outer) continue;
          dR = fabsf(rr - R) - half;
          wantT = dR < tLim;
          wantV = hasValue && dR < vLim;
          if (!wantT && !wantV) continue;
        }
        float rel = 0.f;
        bool haveRel = false;
        if (wantT) {
          int side = gxArcSide(tr, dx, dy, tol);
          if (side < 0) {
            rel = atan2f(dy, dx) * (180.f / 3.14159265f) - a0;
            while (rel < 0.f) rel += 360.f;
            while (rel >= 360.f) rel -= 360.f;
            haveRel = true;
            side = rel <= sweep ? 1 : 0;
          }
          float dT = dR;
          if (!side) {  // nearest end cap
            const float q0 = (px - sx) * (px - sx) + (py - sy) * (py - sy);
            const float q1 = (px - tr.ex) * (px - tr.ex) + (py - tr.ey) * (py - tr.ey);
            if (q0 >= capT2 && q1 >= capT2) {
              dT = 1.f;
            } else {
              const float d0 = sqrtf(q0), d1 = sqrtf(q1);
              dT = (d0 < d1 ? d0 : d1) - half;
            }
          }
          if (dT < 0.5f) gxBlendAt(p, track, gxCovA(0.5f - dT, trackA));
        }
        if (!wantV) continue;
        // Inside the value arc the gradient needs the angle anyway, so the
        // cross products only weed out the pixels beyond its end.
        if (sideV == -2) sideV = gxArcSide(va, dx, dy, tol);
        if (sideV != 0) {
          if (!haveRel) {
            rel = atan2f(dy, dx) * (180.f / 3.14159265f) - a0;
            while (rel < 0.f) rel += 360.f;
            while (rel >= 360.f) rel -= 360.f;
          }
          sideV = rel <= vSweep ? 1 : 0;
        }
        float dV = dR;
        GxRGB col;
        if (sideV) {
          col = grad(rel / sweep);
        } else {
          const float q0 = (px - sx) * (px - sx) + (py - sy) * (py - sy);
          const float q1 = (px - va.ex) * (px - va.ex) + (py - va.ey) * (py - va.ey);
          if (q0 >= capV2 && q1 >= capV2) continue;
          const float d0 = sqrtf(q0), d1 = sqrtf(q1);
          if (d0 < d1) {
            dV = d0 - half;
            col = colStart;
          } else {
            dV = d1 - half;
            col = colEnd;
          }
        }
        if (dV < 0.5f) gxBlendAt(p, col, gxCovA(0.5f - dV, 255));
        if (glowA > 0 && dV > -half && dV < glowPx) {
          int ga = glowA;  // dV <= 0: g = 1
          if (dV > 0.f) {
            const float gq = 1.f - dV * invGlow;
            if (!(glowQuick && gxTruncIsSafe(gq * gq * fGlowA, ga))) {
              const float g = 1.f - dV / glowPx;
              ga = (int)(g * g * fGlowA);
            }
          }
          gxAddAt(p, col, ga);
        }
      }
    }
  }
  // ticks (quarters) just outside the ring
  for (int i = 0; i <= 4; i++) {
    float an = (a0 + sweep * (float)i / 4.f) * (3.14159265f / 180.f);
    float r0 = R + half + 3.0f, r1 = R + half + 5.0f;
    gxLine(cv, cx + r0 * cosf(an), cy + r0 * sinf(an), cx + r1 * cosf(an), cy + r1 * sinf(an), 1.1f,
           GX_RGB(170, 180, 230), 70);
  }
  if (hasValue) {  // spark at the head
    float an = (a0 + vSweep) * (3.14159265f / 180.f);
    float hx = cx + R * cosf(an), hy = cy + R * sinf(an);
    gxGlow(cv, hx, hy, half * 2.8f, grad(frac), 90);
    gxDisc(cv, hx, hy, half * 0.42f, GX_RGB(255, 255, 255), 230);
  }
}

// -----------------------------------------------------------------------------
// Text (4bpp anti-aliased glyphs). '\x7F' renders a degree sign.
// align: 0 = left, 1 = centre, 2 = right (relative to x). y = baseline.
// -----------------------------------------------------------------------------
static inline const GxGlyph* gxGlyphOf(const GxFont* f, char ch) {
  uint8_t c = (uint8_t)ch;
  if (c < f->first || c > f->last) {
    c = '?';
    if (c < f->first || c > f->last) c = f->first;  // font without '?'
  }
  return &f->glyph[c - f->first];
}

static inline int gxTextWidth(const GxFont* f, const char* s, int tracking = 0) {
  int w = 0, n = 0;
  for (const char* p = s; *p; p++, n++) w += gxGlyphOf(f, *p)->adv;
  if (n > 1) w += tracking * (n - 1);
  return w;
}

static inline int gxText(GxCanvas& cv, const GxFont* f, int x, int y, const char* s, GxRGB c, int a = 255,
                         int tracking = 0, int align = 0, GxRGB c2 = 0xFF000000u) {
  int tw = gxTextWidth(f, s, tracking);
  if (a <= 0) return tw;       // every pixel would get alpha 0
  if (a > 3825) a = 3825;      // from 255 * 255 / 17 on, every glyph level is opaque
  if (align == 1) x -= tw / 2;
  else if (align == 2) x -= tw;
  const bool grad = (c2 != 0xFF000000u) && tw > 0;
  // blend weight (0..256) of the 15 glyph levels; 0 = leave the pixel alone
  uint16_t lut[16];
  lut[0] = 0;
  for (int v = 1; v < 16; v++) {
    int al = (v * 17 * a) / 255;
    if (al > 255) al = 255;
    lut[v] = al > 0 ? (uint16_t)gxA256(al) : (uint16_t)0;
  }
  const int bx1 = cv.x0 + cv.w, by1 = cv.y0 + cv.h;
  int pen = x;
  for (const char* p = s; *p; p++) {
    const GxGlyph* g = gxGlyphOf(f, *p);
    const int gx0 = pen + g->dx, gy0 = y + g->dy;
    // part of the glyph box that lies in the band
    const int xa = gx0 < cv.x0 ? cv.x0 - gx0 : 0, xb = gx0 + g->w > bx1 ? bx1 - gx0 : g->w;
    const int ya = gy0 < cv.y0 ? cv.y0 - gy0 : 0, yb = gy0 + g->h > by1 ? by1 - gy0 : g->h;
    if (xa < xb && ya < yb) {
      const uint8_t* bm = f->bmp + g->off;
      if (!grad) {
        for (int yy = ya; yy < yb; yy++) {
          int idx = yy * g->w + xa;
          GxRGB* q = gxPx(cv, gx0 + xa, gy0 + yy);
          for (int xx = xa; xx < xb; xx++, idx++, q++) {
            const int v = (bm[idx >> 1] >> ((idx & 1) ? 0 : 4)) & 0x0F;
            if (lut[v]) gxMixPx(q, c, lut[v]);
          }
        }
      } else {  // horizontal gradient: one colour per pixel column
        for (int xx = xa; xx < xb; xx++) {
          const int sx = gx0 + xx;
          const GxRGB col = gxLerp(c, c2, (float)(sx - x) / (float)tw);
          int idx = ya * g->w + xx;
          GxRGB* q = gxPx(cv, sx, gy0 + ya);
          for (int yy = ya; yy < yb; yy++, idx += g->w, q += cv.w) {
            const int v = (bm[idx >> 1] >> ((idx & 1) ? 0 : 4)) & 0x0F;
            if (lut[v]) gxMixPx(q, col, lut[v]);
          }
        }
      }
    }
    pen += g->adv + tracking;
  }
  return tw;
}

// -----------------------------------------------------------------------------
// Smooth time-series plot (monotone cubic Hermite / Fritsch-Carlson, so the
// curve never overshoots the data). Newest sample at plot right edge, fixed
// time scale of `capacity` samples across the plot width.
// -----------------------------------------------------------------------------
struct GxPlotStyle {
  GxRGB colA, colB;  // line gradient left -> right
  float width;       // line width (px)
  int fillA;         // area fill alpha at the curve (0 = none)
  int glowA;         // additive glow alpha (0 = none)
  int lineA;         // line alpha
  bool marker;       // glowing dot on the newest sample
};

#ifndef GX_PLOT_MAX
#define GX_PLOT_MAX 256
#endif

// m must have room for n tangents
static inline void gxMonotoneTangents(const float* v, int n, float* m) {
  if (n < 2) {
    if (n == 1) m[0] = 0.f;
    return;
  }
  m[0] = v[1] - v[0];
  m[n - 1] = v[n - 1] - v[n - 2];
  for (int i = 1; i < n - 1; i++) {
    const float dl = v[i] - v[i - 1], dr = v[i + 1] - v[i];
    if (dl * dr <= 0.f) m[i] = 0.f;
    else m[i] = 0.5f * (dl + dr);
  }
  for (int i = 0; i < n - 1; i++) {
    const float delta = v[i + 1] - v[i];
    if (delta == 0.f) {
      m[i] = 0.f;
      m[i + 1] = 0.f;
      continue;
    }
    float a = m[i] / delta, b = m[i + 1] / delta;
    float s = a * a + b * b;
    if (s > 9.f) {
      float t = 3.f / sqrtf(s);
      m[i] = t * a * delta;
      m[i + 1] = t * b * delta;
    }
  }
}

// Evaluate the Hermite spline at sample-space position u in [0, n-1]
static inline float gxHermite(const float* v, const float* m, int n, float u, float* deriv) {
  if (n == 1) {
    if (deriv) *deriv = 0.f;
    return v[0];
  }
  if (!(u > 0.f)) u = 0.f;
  if (u >= (float)(n - 1)) u = (float)(n - 1) - 1e-4f;
  int i = (int)u;
  float t = u - (float)i;
  float t2 = t * t, t3 = t2 * t;
  float h00 = 2 * t3 - 3 * t2 + 1, h10 = t3 - 2 * t2 + t, h01 = -2 * t3 + 3 * t2, h11 = t3 - t2;
  if (deriv) {
    float d00 = 6 * t2 - 6 * t, d10 = 3 * t2 - 4 * t + 1, d01 = -6 * t2 + 6 * t, d11 = 3 * t2 - 2 * t;
    *deriv = d00 * v[i] + d10 * m[i] + d01 * v[i + 1] + d11 * m[i + 1];
  }
  return h00 * v[i] + h10 * m[i] + h01 * v[i + 1] + h11 * m[i + 1];
}

// The line is stroked as the set of pixels within width/2 of the curve, with
// the curve taken as a polyline that has a vertex on every pixel column edge
// and centre. Each pixel is written once, with the distance to the nearest
// piece of that polyline (pieces up to `reach` px to the left and right are
// considered), so steep parts are closed and as thick as flat ones, and the
// translucent line / additive glow never overlap themselves.
#ifndef GX_PLOT_REACH_MAX
#define GX_PLOT_REACH_MAX 8  // largest width/2 + glow radius (px) with exact distances
#endif
#define GX_PLOT_RING 64      // vertices kept around the current column (power of two)
#if 4 * GX_PLOT_REACH_MAX + 1 > GX_PLOT_RING
#error "GX_PLOT_REACH_MAX is too large for GX_PLOT_RING"
#endif

// Work area of gxPlot (static: the renderer is not re-entrant, and this keeps
// about 2.5 KB off the stack of the calling task). Everything in it is
// written before it is read within one call.
struct GxPlotWork {
  float m[GX_PLOT_MAX];     // spline tangents
  float y[GX_PLOT_RING];    // polyline vertex j (at x = first column + j/2), stored at j % GX_PLOT_RING
  float dy[GX_PLOT_RING];   // piece j joins vertex j and j + 1: y[j + 1] - y[j]
  float len2[GX_PLOT_RING]; // squared length of piece j
  float inv[GX_PLOT_RING];  // 1 / len2
  float gap2[2 * GX_PLOT_REACH_MAX];  // squared horizontal gap between a column centre and the k-th piece beside it
  float wk[2 * GX_PLOT_REACH_MAX];    // vertical reach at that gap
  GxStepTab glow;           // glow alpha by squared distance
};

// Squared distance from a pixel centre P to one polyline piece, kept in
// `best` if smaller. The piece runs from A to A + (0.5, bay); (pax, pay) =
// P - A.
GX_INLINE void gxPlotPiece(float pax, float pay, float bay, float len2, float inv, float& best) {
  const float num = pax * 0.5f + pay * bay;  // (P - A) . (B - A)
  float d2;
  if (num <= 0.f) {  // before the piece: distance to its first vertex
    d2 = pax * pax + pay * pay;
  } else if (num >= len2) {  // past it: distance to its second vertex
    const float ex = pax - 0.5f, ey = pay - bay;
    d2 = ex * ex + ey * ey;
  } else {  // beside it: perpendicular distance
    const float cr = pax * bay - pay * 0.5f;
    d2 = cr * cr * inv;
  }
  if (d2 < best) best = d2;
}

// Glow alpha of a plot pixel at squared distance d2 from the curve
GX_INLINE int gxPlotGlowExact(float d2, float hw, float fGlowA) {
  const float d = sqrtf(d2) - hw;
  if (!(d < 4.f)) return 0;
  const float g = d <= 0.f ? 1.f : 1.f - d / 4.f;
  return (int)(g * g * fGlowA);
}

// v: oldest..newest (n samples)
static inline void gxPlot(GxCanvas& cv, GxRect plot, const float* v, int n, int capacity, float vmin, float vmax,
                          const GxPlotStyle& style) {
  if (n <= 0 || !(vmax > vmin) || plot.w <= 0 || plot.h <= 0) return;
  GxPlotStyle st = style;
  st.fillA = gxAlphaIn(st.fillA);
  st.glowA = gxAlphaIn(st.glowA);
  st.lineA = gxAlphaIn(st.lineA);
  if (n > GX_PLOT_MAX) {
    v += n - GX_PLOT_MAX;
    n = GX_PLOT_MAX;
  }
  const float xr = (float)(plot.x + plot.w);
  const float dxs = (float)plot.w / (float)(capacity > 1 ? capacity - 1 : 1);  // px per sample
  const float xOld = xr - dxs * (float)(n - 1);
  const float ky = (float)plot.h / (vmax - vmin);
  const float yb = (float)(plot.y + plot.h);
  const float hw = st.width * 0.5f;

  // Rows the curve may touch: the band, and the plot area plus 3 px of
  // overshoot (same limits for the line, the glow and the fill).
  const int rT = cv.y0 > plot.y - 3 ? cv.y0 : plot.y - 3;
  const int rB = cv.y0 + cv.h < plot.y + plot.h + 3 ? cv.y0 + cv.h : plot.y + plot.h + 3;
  // Columns: first .. last one whose centre is within half a sample of the
  // data, inside the plot and the band.
  int cxa = gxClampToInt(floorf(xOld), plot.x, plot.x + plot.w), cxb = plot.x + plot.w - 1;
  if (n == 1) cxa = cxb;
  while (n > 1 && cxa <= cxb && ((float)cxa + 0.5f - xOld) / dxs < -0.5f) cxa++;
  const int xs = cxa > cv.x0 ? cxa : cv.x0;
  const int xe = cxb + 1 < cv.x0 + cv.w ? cxb + 1 : cv.x0 + cv.w;

  if (xs < xe && rT < rB) {
    static GxPlotWork w;
    gxMonotoneTangents(v, n, w.m);

    // Reach of the stroke beyond its half width: the 0.5 px of the coverage
    // ramp, or as far as the glow (radius 4 px) still has an alpha of 1.
    float glowR = 0.5f;
    if (st.glowA > 0) {
      const float gr = 4.f * (1.f - 1.f / sqrtf((float)st.glowA)) * 1.0002f + 0.01f;
      if (gr > glowR) glowR = gr;
    }
    const float reach = hw + glowR;
    const float reachW = reach < (float)GX_PLOT_REACH_MAX ? reach : (float)GX_PLOT_REACH_MAX;
    const bool hasLine = reach > 0.f;
    const float reach2 = reach * reach;
    // S = number of pieces on each side of a column centre that can be within reach
    int S = hasLine ? (int)ceilf(2.f * reachW) : 1;
    if (S < 1) S = 1;
    for (int kq = 0; kq < S; kq++) {
      const float gp = 0.5f * (float)kq;
      w.gap2[kq] = gp * gp;
      w.wk[kq] = reach2 > w.gap2[kq] ? sqrtf(reach2 - w.gap2[kq]) : 0.f;
    }
    const float fullIn2 = hw > 0.5f ? (hw - 0.5f) * (hw - 0.5f) : -1.f;  // up to here: more than 0.5 px inside the stroke
    const float edge2 = (hw + 0.502f) * (hw + 0.502f);                   // from here on: no line coverage, glow only
    const float fGlowA = (float)st.glowA;
    const bool glowTab = st.glowA > 0 && st.glowA < GX_STEP_LEVELS;
    if (glowTab) gxStepInit(w.glow, st.glowA);
    const int M = GX_PLOT_RING - 1;
    const int J = 2 * (cxb - cxa + 1);  // last vertex: right edge of the last column
    int jHave = -1;                     // vertices up to here are in the ring

    for (int x = xs; x < xe; x++) {
      const float xc = (float)x + 0.5f;
      const int jc = 2 * (x - cxa) + 1;  // vertex at the centre of this column
      const int jLo = jc - S > 0 ? jc - S : 0, jHi = jc + S < J ? jc + S : J;
      // vertices / pieces that have come into reach
      for (int j = (jHave + 1 > jLo ? jHave + 1 : jLo); j <= jHi; j++) {
        const float xv = xc + 0.5f * (float)(j - jc);
        const float u = (n == 1) ? 0.f : (xv - xOld) / dxs;
        float yv = yb - (gxHermite(v, w.m, n, u, NULL) - vmin) * ky;
        yv = yv > 1e6f ? 1e6f : (yv < -1e6f ? -1e6f : yv);  // far off any screen; keeps the squares below finite
        w.y[j & M] = yv;
        if (j > jLo) {
          const float d = yv - w.y[(j - 1) & M];
          w.dy[(j - 1) & M] = d;
          w.len2[(j - 1) & M] = 0.25f + d * d;
          w.inv[(j - 1) & M] = 1.f / (0.25f + d * d);
        }
      }
      jHave = jHi;
      const float yc = w.y[jc & M];  // curve at the column centre
      if (!(yc == yc)) continue;     // NaN sample
      const GxRGB col = gxLerp(st.colA, st.colB, (xc - (float)plot.x) / (float)plot.w);

      // area fill below the curve, fading out towards the bottom
      if (st.fillA > 0) {
        const int fT = gxClampToInt(floorf(yc), rT, rB);
        const int fB = rB < plot.y + plot.h ? rB : plot.y + plot.h;
        if (fT < fB) {
          const float den = fmaxf(1.f, yb - yc), inv = 1.f / den, fA = (float)st.fillA;
          const bool quick = st.fillA <= 1024;
          GxRGB* p = gxPx(cv, x, fT);
          for (int y = fT; y < fB; y++, p += cv.w) {
            const float py = (float)y + 0.5f;
            if (py < yc) continue;
            const float tq = 1.f - (py - yc) * inv;  // quick 1 - t
            int aa = 0;
            if (!(quick && gxTruncIsSafe(tq * tq * fA, aa))) {
              float t = (py - yc) / den;
              float al = (1.f - t);
              al = al * al * fA;
              aa = (int)al;
            }
            if (aa <= 0) break;  // the alpha only falls further down
            gxBlendAt(p, col, aa);
          }
        }
      }

      // glow + line
      if (!hasLine) continue;
      // Rows within reach of the polyline: every vertex with the vertical
      // reach of the nearest piece that ends in it.
      float lo = 1e30f, hi = -1e30f;
      for (int j = jLo; j <= jHi; j++) {
        const int i = j - jc;
        const float r = w.wk[i > 0 ? i - 1 : (i < 0 ? -i - 1 : 0)], yv = w.y[j & M];
        if (yv - r < lo) lo = yv - r;
        if (yv + r > hi) hi = yv + r;
      }
      const int y0 = gxClampToInt(floorf(lo), rT, rB), y1 = gxClampToInt(ceilf(hi), rT, rB);
      if (y0 >= y1) continue;
      // The steepest piece around tells how far to the side the nearest
      // point can be. With |slope| <= s everywhere, a point of the polyline
      // t px to the side of the column is no nearer to a pixel than the
      // curve point right above / below it (dy away) once t >= 2 s |dy|
      // (and never once t >= |dy|). The k-th piece to the side starts k/2 px
      // away, so only k < 2 t have to be looked at. 1 % and 0.05 px of margin
      // keep rounding out of it. (A piece next to a NaN sample has no
      // slope: then every piece is looked at.)
      float dMax = 0.f;
      bool bounded = true;
      for (int j = jLo; j < jHi; j++) {
        const float a = fabsf(w.dy[j & M]);
        if (a > dMax) dMax = a;
        if (!(a == a)) bounded = false;
      }
      const float lipK = 2.02f * (dMax < 0.25f ? 4.f * dMax : 1.f);  // slope = dy / 0.5
      GxRGB* p = gxPx(cv, x, y0);
      for (int y = y0; y < y1; y++, p += cv.w) {
        const float py = (float)y + 0.5f;
        float best = reach2;
        const float kf = fabsf(py - yc) * lipK + 1.1f;
        const int kqLim = (bounded && kf < (float)S) ? (int)kf : S;
        for (int kq = 0; kq < kqLim; kq++) {
          // pieces from here on are at least this far away sideways
          if (kq && !(w.gap2[kq] < best * 1.001f + 1e-3f)) break;
          int j = jc + kq;  // piece on the right, starts kq/2 px right of the centre
          if (j < jHi) gxPlotPiece(-0.5f * (float)kq, py - w.y[j & M], w.dy[j & M], w.len2[j & M], w.inv[j & M], best);
          j = jc - 1 - kq;  // piece on the left, starts (kq+1)/2 px left of the centre
          if (j >= jLo) gxPlotPiece(0.5f * (float)(kq + 1), py - w.y[j & M], w.dy[j & M], w.len2[j & M], w.inv[j & M], best);
        }
        if (!(best < reach2)) continue;
        if (best <= fullIn2) {  // well inside the stroke: full glow, full line
          gxAddAt(p, col, st.glowA);
          gxBlendAt(p, col, st.lineA);
          continue;
        }
        if (glowTab && best >= edge2) {  // beside the stroke: glow only
          int ga;
          if (!gxStepFind(w.glow, best, ga)) {
            ga = gxPlotGlowExact(best, hw, fGlowA);
            gxStepLearn(w.glow, best, ga);
          }
          gxAddAt(p, col, ga);
          continue;
        }
        const float d = sqrtf(best) - hw;
        if (st.glowA > 0 && d < 4.f) {
          float g = d <= 0.f ? 1.f : 1.f - d / 4.f;
          gxAddAt(p, col, (int)(g * g * fGlowA));
        }
        if (d < 0.5f) gxBlendAt(p, col, gxCovA(0.5f - d, st.lineA));
      }
    }
  }
  if (!st.marker) return;
  // newest point marker
  float vl = v[n - 1];
  float yl = yb - (vl - vmin) * ky;
  GxRGB cl = st.colB;
  gxGlow(cv, xr - 0.5f, yl, 6.f, cl, 110);
  gxDisc(cv, xr - 0.5f, yl, 1.9f, GX_RGB(255, 255, 255), 235);
}

#endif  // GX_GFX_H
