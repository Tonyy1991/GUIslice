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
// =============================================================================
#pragma once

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

static inline float gxClampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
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
// Pixel operations (all bounds checked against the band)
// -----------------------------------------------------------------------------
static inline bool gxInside(const GxCanvas& cv, int x, int y) {
  return x >= cv.x0 && y >= cv.y0 && x < cv.x0 + cv.w && y < cv.y0 + cv.h;
}
static inline GxRGB* gxPx(const GxCanvas& cv, int x, int y) {
  return &cv.px[(y - cv.y0) * cv.w + (x - cv.x0)];
}

// Normal "over" blend, alpha 0..255
static inline void gxBlend(GxCanvas& cv, int x, int y, GxRGB c, int a) {
  if (a <= 0 || !gxInside(cv, x, y)) return;
  if (a > 255) a = 255;
  int a256 = a + (a >> 7);  // 0..256
  int ia = 256 - a256;
  GxRGB* p = gxPx(cv, x, y);
  GxRGB d = *p;
  int r = (gxR(d) * ia + gxR(c) * a256) >> 8;
  int g = (gxG(d) * ia + gxG(c) * a256) >> 8;
  int b = (gxB(d) * ia + gxB(c) * a256) >> 8;
  *p = GX_RGB(r, g, b);
}

// Additive blend (light / glow), alpha 0..255
static inline void gxAdd(GxCanvas& cv, int x, int y, GxRGB c, int a) {
  if (a <= 0 || !gxInside(cv, x, y)) return;
  if (a > 255) a = 255;
  int a256 = a + (a >> 7);
  GxRGB* p = gxPx(cv, x, y);
  GxRGB d = *p;
  int r = gxR(d) + ((gxR(c) * a256) >> 8);
  int g = gxG(d) + ((gxG(c) * a256) >> 8);
  int b = gxB(d) + ((gxB(c) * a256) >> 8);
  *p = GX_RGB(r > 255 ? 255 : r, g > 255 ? 255 : g, b > 255 ? 255 : b);
}

// Coverage (0..1) helper -> alpha
static inline int gxCovA(float cov, int a) { return (int)(gxClampf(cov, 0.f, 1.f) * (float)a + 0.5f); }

// Clip a rectangle to the band; returns false if empty
static inline bool gxClip(const GxCanvas& cv, int& x0, int& y0, int& x1, int& y1) {
  if (x0 < cv.x0) x0 = cv.x0;
  if (y0 < cv.y0) y0 = cv.y0;
  if (x1 > cv.x0 + cv.w) x1 = cv.x0 + cv.w;
  if (y1 > cv.y0 + cv.h) y1 = cv.y0 + cv.h;
  return x0 < x1 && y0 < y1;
}

// -----------------------------------------------------------------------------
// Output: RGB888 band -> dithered RGB565 -> display
// -----------------------------------------------------------------------------
typedef void (*GxPushFn)(int x, int y, int w, int h, const uint16_t* rgb565);
static GxPushFn g_gxPush = NULL;
static inline void gxSetPushFn(GxPushFn fn) { g_gxPush = fn; }

static const uint8_t kGxBayer4[16] = {0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5};

static inline uint16_t gxTo565(GxRGB c, int x, int y) {
  int d = kGxBayer4[((y & 3) << 2) | (x & 3)];  // 0..15
  int r = (gxR(c) + (d >> 1)) >> 3;              // +0..7 before /8
  int g = (gxG(c) + (d >> 2)) >> 2;              // +0..3 before /4
  int b = (gxB(c) + (d >> 1)) >> 3;
  if (r > 31) r = 31;
  if (g > 63) g = 63;
  if (b > 31) b = 31;
  return (uint16_t)((r << 11) | (g << 5) | b);
}

// Converts the band in place (uint16 written over the uint32 buffer: index i
// as uint16 lives at byte 2i, which is never ahead of the uint32 being read at
// byte 4i) and hands it to the push callback.
static inline void gxPresent(GxCanvas& cv) {
  uint16_t* out = (uint16_t*)cv.px;
  int n = 0;
  for (int y = 0; y < cv.h; y++) {
    for (int x = 0; x < cv.w; x++, n++) {
      out[n] = gxTo565(cv.px[n], cv.x0 + x, cv.y0 + y);
    }
  }
  if (g_gxPush) g_gxPush(cv.x0, cv.y0, cv.w, cv.h, out);
}

// -----------------------------------------------------------------------------
// Memory hooks
//   large: background caches (device: PSRAM only, may return NULL)
//   scratch: band buffer (device: fast internal RAM first)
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

static inline GxRGB gxSpaceAt(int x, int y, bool stars) {
  float fx = (float)x + 0.5f, fy = (float)y + 0.5f;
  float r, g, b;
  gxSpaceSmoothF(fx, fy, r, g, b);
  if (stars) {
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
      float sp = gxHashF(x * 3 + 7, y * 5 + 3);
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
        uint32_t h = gxHash2(cx * 7919 + 13, cy * 104729 + 7);
        if ((h & 0xFF) >= 96) continue;  // ~37% of cells hold a star
        float sx = (float)(cx * C) + 1.5f + (float)((h >> 8) & 0xFF) * (7.0f / 255.f);
        float sy = (float)(cy * C) + 1.5f + (float)((h >> 16) & 0xFF) * (7.0f / 255.f);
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
  int ir = (int)(r + 0.5f), ig = (int)(g + 0.5f), ib = (int)(b + 0.5f);
  return GX_RGB(gxClampi(ir, 0, 255), gxClampi(ig, 0, 255), gxClampi(ib, 0, 255));
}

// Optional caches of both layers (2 x 217 KB, PSRAM recommended)
static GxRGB* g_gxBgStars = NULL;
static GxRGB* g_gxBgSmooth = NULL;

static inline void gxBuildSpaceCache() {
  if (!g_gxBgStars) g_gxBgStars = (GxRGB*)gxAllocLarge((size_t)GX_SCREEN_W * GX_SCREEN_H * sizeof(GxRGB));
  if (!g_gxBgSmooth) g_gxBgSmooth = (GxRGB*)gxAllocLarge((size_t)GX_SCREEN_W * GX_SCREEN_H * sizeof(GxRGB));
  if (!g_gxBgStars && !g_gxBgSmooth) return;  // no PSRAM: compute per pixel instead
  for (int y = 0; y < GX_SCREEN_H; y++) {
    for (int x = 0; x < GX_SCREEN_W; x++) {
      if (g_gxBgStars) g_gxBgStars[y * GX_SCREEN_W + x] = gxSpaceAt(x, y, true);
      if (g_gxBgSmooth) g_gxBgSmooth[y * GX_SCREEN_W + x] = gxSpaceAt(x, y, false);
    }
  }
}

static inline GxRGB gxBgStars(int x, int y) {
  if (g_gxBgStars && x >= 0 && y >= 0 && x < GX_SCREEN_W && y < GX_SCREEN_H) return g_gxBgStars[y * GX_SCREEN_W + x];
  return gxSpaceAt(x, y, true);
}
static inline GxRGB gxBgSmooth(int x, int y) {
  if (g_gxBgSmooth && x >= 0 && y >= 0 && x < GX_SCREEN_W && y < GX_SCREEN_H) return g_gxBgSmooth[y * GX_SCREEN_W + x];
  return gxSpaceAt(x, y, false);
}

static inline void gxFillSpace(GxCanvas& cv) {
  for (int y = 0; y < cv.h; y++) {
    int sy = cv.y0 + y;
    if (g_gxBgStars && sy >= 0 && sy < GX_SCREEN_H && cv.x0 >= 0 && cv.x0 + cv.w <= GX_SCREEN_W) {
      memcpy(&cv.px[y * cv.w], &g_gxBgStars[sy * GX_SCREEN_W + cv.x0], (size_t)cv.w * sizeof(GxRGB));
    } else {
      for (int x = 0; x < cv.w; x++) cv.px[y * cv.w + x] = gxBgStars(cv.x0 + x, sy);
    }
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
// Shapes
// -----------------------------------------------------------------------------
static inline void gxDisc(GxCanvas& cv, float cx, float cy, float rad, GxRGB c, int a, bool additive = false) {
  int x0 = (int)floorf(cx - rad - 1.f), y0 = (int)floorf(cy - rad - 1.f);
  int x1 = (int)ceilf(cx + rad + 1.f), y1 = (int)ceilf(cy + rad + 1.f);
  if (!gxClip(cv, x0, y0, x1, y1)) return;
  for (int y = y0; y < y1; y++) {
    for (int x = x0; x < x1; x++) {
      float dx = (float)x + 0.5f - cx, dy = (float)y + 0.5f - cy;
      float d = sqrtf(dx * dx + dy * dy) - rad;
      int aa = gxCovA(0.5f - d, a);
      if (additive) gxAdd(cv, x, y, c, aa); else gxBlend(cv, x, y, c, aa);
    }
  }
}

// Soft radial glow (additive), falloff (1-d/r)^2
static inline void gxGlow(GxCanvas& cv, float cx, float cy, float rad, GxRGB c, int a) {
  int x0 = (int)floorf(cx - rad), y0 = (int)floorf(cy - rad);
  int x1 = (int)ceilf(cx + rad), y1 = (int)ceilf(cy + rad);
  if (!gxClip(cv, x0, y0, x1, y1)) return;
  for (int y = y0; y < y1; y++) {
    for (int x = x0; x < x1; x++) {
      float dx = (float)x + 0.5f - cx, dy = (float)y + 0.5f - cy;
      float d = sqrtf(dx * dx + dy * dy) / rad;
      if (d >= 1.f) continue;
      float f = (1.f - d) * (1.f - d);
      gxAdd(cv, x, y, c, (int)(f * (float)a));
    }
  }
}

// Thick anti-aliased line with round caps
static inline void gxLine(GxCanvas& cv, float ax, float ay, float bx, float by, float width, GxRGB c, int a) {
  float r = width * 0.5f;
  int x0 = (int)floorf((ax < bx ? ax : bx) - r - 1.f), y0 = (int)floorf((ay < by ? ay : by) - r - 1.f);
  int x1 = (int)ceilf((ax > bx ? ax : bx) + r + 1.f), y1 = (int)ceilf((ay > by ? ay : by) + r + 1.f);
  if (!gxClip(cv, x0, y0, x1, y1)) return;
  for (int y = y0; y < y1; y++) {
    for (int x = x0; x < x1; x++) {
      float d = gxSdSegment((float)x + 0.5f, (float)y + 0.5f, ax, ay, bx, by) - r;
      gxBlend(cv, x, y, c, gxCovA(0.5f - d, a));
    }
  }
}

// Anti-aliased filled triangle (any winding)
static inline void gxTriangle(GxCanvas& cv, float ax, float ay, float bx, float by, float cx, float cy, GxRGB c, int a) {
  float area = (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
  if (fabsf(area) < 1e-4f) return;
  if (area < 0.f) {  // make counter-clockwise in screen space
    float tx = bx, ty = by;
    bx = cx; by = cy; cx = tx; cy = ty;
  }
  int x0 = (int)floorf(fminf(ax, fminf(bx, cx)) - 1.f), y0 = (int)floorf(fminf(ay, fminf(by, cy)) - 1.f);
  int x1 = (int)ceilf(fmaxf(ax, fmaxf(bx, cx)) + 1.f), y1 = (int)ceilf(fmaxf(ay, fmaxf(by, cy)) + 1.f);
  if (!gxClip(cv, x0, y0, x1, y1)) return;
  const float P[3][2] = {{ax, ay}, {bx, by}, {cx, cy}};
  for (int y = y0; y < y1; y++) {
    for (int x = x0; x < x1; x++) {
      float px = (float)x + 0.5f, py = (float)y + 0.5f;
      float dmax = -1e9f;
      for (int e = 0; e < 3; e++) {
        float ex = P[(e + 1) % 3][0] - P[e][0], ey = P[(e + 1) % 3][1] - P[e][1];
        float len = sqrtf(ex * ex + ey * ey);
        // signed distance to the edge line (negative on the interior side,
        // given the winding normalised above)
        float d = ((px - P[e][0]) * ey - (py - P[e][1]) * ex) / len;
        if (d > dmax) dmax = d;
      }
      gxBlend(cv, x, y, c, gxCovA(0.5f - dmax, a));
    }
  }
}

// Horizontal dashed / solid hairline
static inline void gxHLine(GxCanvas& cv, int x0, int x1, int y, GxRGB c, int a, int dashOn = 0, int dashOff = 0) {
  for (int x = x0; x < x1; x++) {
    if (dashOn > 0 && ((x - x0) % (dashOn + dashOff)) >= dashOn) continue;
    gxBlend(cv, x, y, c, a);
  }
}

// -----------------------------------------------------------------------------
// Frosted glass card
//   - inside: background is replaced by the star-less "smooth" layer (frost),
//     brightened with a vertical sheen + optional accent glow from a corner
//   - edge: 1 px bevel border, bright on top, dim at the bottom
// -----------------------------------------------------------------------------
static inline void gxGlassCard(GxCanvas& cv, GxRect r, float rad, GxRGB accent, int accentA) {
  int x0 = r.x - 1, y0 = r.y - 1, x1 = r.x + r.w + 1, y1 = r.y + r.h + 1;
  if (!gxClip(cv, x0, y0, x1, y1)) return;
  const float fx = (float)r.x, fy = (float)r.y, fw = (float)r.w, fh = (float)r.h;
  const float acx = fx + fw * 0.12f, acy = fy + fh * 1.05f;  // accent glow from bottom-left
  const float arad = fmaxf(fw, fh) * 0.95f;
  for (int y = y0; y < y1; y++) {
    float vy = ((float)y + 0.5f - fy) / fh;  // 0 top .. 1 bottom
    for (int x = x0; x < x1; x++) {
      float px = (float)x + 0.5f, py = (float)y + 0.5f;
      float d = gxSdRoundRect(px, py, fx, fy, fw, fh, rad);
      float cov = gxClampf(0.5f - d, 0.f, 1.f);
      if (cov <= 0.f) continue;
      GxRGB* p = gxPx(cv, x, y);
      // frost: blend toward star-less layer
      GxRGB sm = gxBgSmooth(x, y);
      int fa = (int)(cov * 235.f);
      int ia = 256 - fa;
      GxRGB o = *p;
      *p = GX_RGB((gxR(o) * ia + gxR(sm) * fa) >> 8, (gxG(o) * ia + gxG(sm) * fa) >> 8, (gxB(o) * ia + gxB(sm) * fa) >> 8);
      // sheen (white veil, stronger at the top)
      float sheen = 20.f - 12.f * gxClampf(vy, 0.f, 1.f);
      gxBlend(cv, x, y, GX_RGB(200, 210, 255), (int)(sheen * cov));
      // accent glow
      if (accentA > 0) {
        float dx = px - acx, dy = py - acy;
        float dd = sqrtf(dx * dx + dy * dy) / arad;
        if (dd < 1.f) gxAdd(cv, x, y, accent, (int)((1.f - dd) * (1.f - dd) * (float)accentA * cov));
      }
      // bevel border (1px inside the edge)
      float s = 1.f - fabsf(d + 0.75f);
      if (s > 0.f) {
        float ba = 118.f - 88.f * gxSmooth01(vy * 1.3f);
        gxBlend(cv, x, y, GX_RGB(205, 215, 255), (int)(ba * s * cov));
      }
      // inner top highlight
      if (vy < 0.5f) {
        float s2 = 1.f - fabsf(d + 2.0f);
        if (s2 > 0.f) gxAdd(cv, x, y, GX_RGB(120, 130, 200), (int)(22.f * s2 * (1.f - vy * 2.f)));
      }
    }
  }
}

// -----------------------------------------------------------------------------
// Ring gauge: round-capped arc with gradient, track, soft neon glow and a
// bright "spark" at the value head. Angles in degrees, screen space
// (0 = +x, 90 = down), sweep is clockwise.
// -----------------------------------------------------------------------------
typedef GxRGB (*GxGradFn)(float t);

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

static inline void gxRing(GxCanvas& cv, float cx, float cy, float R, float thick, float a0, float sweep,
                          float frac, GxGradFn grad, GxRGB track, int trackA, float glowPx, int glowA) {
  frac = gxClampf(frac, 0.f, 1.f);
  float half = thick * 0.5f;
  float ext = half + glowPx + 2.f;
  int x0 = (int)floorf(cx - R - ext), y0 = (int)floorf(cy - R - ext);
  int x1 = (int)ceilf(cx + R + ext), y1 = (int)ceilf(cy + R + ext);
  if (!gxClip(cv, x0, y0, x1, y1)) return;
  float vSweep = sweep * frac;
  bool hasValue = vSweep > 0.3f;
  float inner = R - half - glowPx - 1.5f, outer = R + half + glowPx + 1.5f;
  for (int y = y0; y < y1; y++) {
    for (int x = x0; x < x1; x++) {
      float px = (float)x + 0.5f, py = (float)y + 0.5f;
      float dx = px - cx, dy = py - cy;
      float rr = sqrtf(dx * dx + dy * dy);
      if (rr < inner || rr > outer) continue;
      float tt;
      float dT = gxArcSd(px, py, cx, cy, R, half, a0, sweep, tt);
      if (dT < 0.5f) gxBlend(cv, x, y, track, gxCovA(0.5f - dT, trackA));
      if (!hasValue) continue;
      float tv;
      float dV = gxArcSd(px, py, cx, cy, R, half, a0, vSweep, tv);
      GxRGB col = grad(tv / sweep);
      if (dV < 0.5f) gxBlend(cv, x, y, col, gxCovA(0.5f - dV, 255));
      if (glowA > 0 && dV > -half && dV < glowPx) {
        float g = dV <= 0.f ? 1.f : (1.f - dV / glowPx);
        gxAdd(cv, x, y, col, (int)(g * g * (float)glowA));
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
  if (c < f->first || c > f->last) c = '?';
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
  if (align == 1) x -= tw / 2;
  else if (align == 2) x -= tw;
  bool grad = (c2 != 0xFF000000u);
  int pen = x;
  for (const char* p = s; *p; p++) {
    const GxGlyph* g = gxGlyphOf(f, *p);
    int gx0 = pen + g->dx, gy0 = y + g->dy;
    if (g->w && g->h && gx0 < cv.x0 + cv.w && gx0 + g->w > cv.x0 && gy0 < cv.y0 + cv.h && gy0 + g->h > cv.y0) {
      const uint8_t* bm = f->bmp + g->off;
      for (int yy = 0; yy < g->h; yy++) {
        int sy = gy0 + yy;
        if (sy < cv.y0 || sy >= cv.y0 + cv.h) continue;
        for (int xx = 0; xx < g->w; xx++) {
          int idx = yy * g->w + xx;
          int v = (bm[idx >> 1] >> ((idx & 1) ? 0 : 4)) & 0x0F;
          if (!v) continue;
          int sx = gx0 + xx;
          GxRGB col = c;
          if (grad && tw > 0) col = gxLerp(c, c2, (float)(sx - x) / (float)tw);
          gxBlend(cv, sx, sy, col, (v * 17 * a) / 255);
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

static inline void gxMonotoneTangents(const float* v, int n, float* m) {
  if (n < 2) {
    if (n == 1) m[0] = 0.f;
    return;
  }
  static float delta[GX_PLOT_MAX];
  for (int i = 0; i < n - 1; i++) delta[i] = v[i + 1] - v[i];
  m[0] = delta[0];
  m[n - 1] = delta[n - 2];
  for (int i = 1; i < n - 1; i++) {
    if (delta[i - 1] * delta[i] <= 0.f) m[i] = 0.f;
    else m[i] = 0.5f * (delta[i - 1] + delta[i]);
  }
  for (int i = 0; i < n - 1; i++) {
    if (delta[i] == 0.f) {
      m[i] = 0.f;
      m[i + 1] = 0.f;
      continue;
    }
    float a = m[i] / delta[i], b = m[i + 1] / delta[i];
    float s = a * a + b * b;
    if (s > 9.f) {
      float t = 3.f / sqrtf(s);
      m[i] = t * a * delta[i];
      m[i + 1] = t * b * delta[i];
    }
  }
}

// Evaluate the Hermite spline at sample-space position u in [0, n-1]
static inline float gxHermite(const float* v, const float* m, int n, float u, float* deriv) {
  if (n == 1) {
    if (deriv) *deriv = 0.f;
    return v[0];
  }
  if (u <= 0.f) u = 0.f;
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

// v: oldest..newest (n samples). Returns x of the newest sample.
static inline void gxPlot(GxCanvas& cv, GxRect plot, const float* v, int n, int capacity, float vmin, float vmax,
                          const GxPlotStyle& st) {
  if (n <= 0 || vmax <= vmin) return;
  if (n > GX_PLOT_MAX) {
    v += n - GX_PLOT_MAX;
    n = GX_PLOT_MAX;
  }
  static float m[GX_PLOT_MAX];
  gxMonotoneTangents(v, n, m);
  const float xr = (float)(plot.x + plot.w);
  const float dxs = (float)plot.w / (float)(capacity > 1 ? capacity - 1 : 1);  // px per sample
  const float xOld = xr - dxs * (float)(n - 1);
  const float ky = (float)plot.h / (vmax - vmin);
  const float yb = (float)(plot.y + plot.h);
  const float hw = st.width * 0.5f;
  int cx0 = (int)floorf(xOld), cx1 = (int)ceilf(xr);
  if (n == 1) cx0 = cx1 - 1;
  int ry0 = cv.y0, ry1 = cv.y0 + cv.h;
  for (int x = cx0; x < cx1; x++) {
    if (x < cv.x0 || x >= cv.x0 + cv.w) continue;
    float xc = (float)x + 0.5f;
    float u = (n == 1) ? 0.f : (xc - xOld) / dxs;
    if (u < -0.5f || u > (float)(n - 1) + 0.5f) continue;
    float dv;
    float val = gxHermite(v, m, n, u, &dv);
    float yc = yb - (val - vmin) * ky;
    float slope = -(dv * ky) / dxs;  // dy/dx in pixels
    float norm = 1.f / sqrtf(1.f + slope * slope);
    GxRGB col = gxLerp(st.colA, st.colB, (xc - (float)plot.x) / (float)plot.w);
    // area fill
    if (st.fillA > 0) {
      int ys = (int)floorf(yc);
      for (int y = ys; y < plot.y + plot.h; y++) {
        if (y < ry0 || y >= ry1) continue;
        float py = (float)y + 0.5f;
        if (py < yc) continue;
        float t = (py - yc) / fmaxf(1.f, yb - yc);
        float a = (1.f - t);
        a = a * a * (float)st.fillA;
        gxBlend(cv, x, y, col, (int)a);
      }
    }
    // glow + line
    int ylo = (int)floorf(yc - hw - 5.f), yhi = (int)ceilf(yc + hw + 5.f);
    for (int y = ylo; y < yhi; y++) {
      if (y < ry0 || y >= ry1 || y < plot.y - 3 || y > plot.y + plot.h + 2) continue;
      float d = fabsf((float)y + 0.5f - yc) * norm - hw;
      if (st.glowA > 0 && d < 4.f) {
        float g = d <= 0.f ? 1.f : 1.f - d / 4.f;
        gxAdd(cv, x, y, col, (int)(g * g * (float)st.glowA));
      }
      if (d < 0.5f) gxBlend(cv, x, y, col, gxCovA(0.5f - d, st.lineA));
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
