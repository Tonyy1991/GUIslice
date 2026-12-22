// =============================================================================
// gx_ui.h - data model + page renderers for the "ATMOS" galaxy air dashboard
//           (GUIslice ex60, LILYGO T-Display-S3 320x170 landscape)
//
// Each renderer draws one screen region (an element) in absolute screen
// coordinates into a GxCanvas band. The sketch wires them to GUIslice
// elements; the desktop preview calls them directly.
// =============================================================================
#pragma once

#include "gx_gfx.h"
#include "gx_font_hero.h"
#include "gx_font_value.h"
#include "gx_font_label.h"
#include "gx_font_small.h"
#include "gx_font_title.h"

#include <stdio.h>

#define GX_DEG "\x7F"  // degree sign slot in the generated fonts

// -----------------------------------------------------------------------------
// History buffers (oldest .. newest), fixed sample period
// -----------------------------------------------------------------------------
#ifndef GX_HIST
#define GX_HIST 180  // 180 x 5 s = 15 minutes
#endif
#define GX_HIST_PERIOD_S 5

struct GxSeries {
  float v[GX_HIST];
  int n;
  void clear() { n = 0; }
  void push(float x) {
    if (n < GX_HIST) {
      v[n++] = x;
    } else {
      memmove(v, v + 1, (GX_HIST - 1) * sizeof(float));
      v[GX_HIST - 1] = x;
    }
  }
  void range(float& lo, float& hi) const {
    lo = 1e30f;
    hi = -1e30f;
    for (int i = 0; i < n; i++) {
      if (v[i] < lo) lo = v[i];
      if (v[i] > hi) hi = v[i];
    }
  }
};

// Ordinary least squares over the last `count` samples of a series.
// x unit = one sample. Returns false if too few samples.
struct GxFit {
  float slope;      // value per sample
  float intercept;  // value at x = 0 (oldest sample used)
  float sigma;      // residual standard deviation
  float meanX, sxx;
  int n;
  float at(float x) const { return intercept + slope * x; }
};

static inline bool gxFitLast(const GxSeries& s, int count, GxFit& f) {
  int n = s.n < count ? s.n : count;
  if (n < 3) return false;
  const float* v = s.v + (s.n - n);
  double sx = 0, sy = 0;
  for (int i = 0; i < n; i++) {
    sx += i;
    sy += v[i];
  }
  double mx = sx / n, my = sy / n, sxx = 0, sxy = 0;
  for (int i = 0; i < n; i++) {
    sxx += (i - mx) * (i - mx);
    sxy += (i - mx) * (v[i] - my);
  }
  if (sxx <= 0) return false;
  double b = sxy / sxx, a = my - b * mx;
  double ss = 0;
  for (int i = 0; i < n; i++) {
    double r = v[i] - (a + b * i);
    ss += r * r;
  }
  f.slope = (float)b;
  f.intercept = (float)a;
  f.sigma = (float)sqrt(ss / (n > 2 ? (n - 2) : 1));
  f.meanX = (float)mx;
  f.sxx = (float)sxx;
  f.n = n;
  return true;
}

// -----------------------------------------------------------------------------
// Model
// -----------------------------------------------------------------------------
enum GxSensorState : uint8_t { GX_SENS_ABSENT = 0, GX_SENS_INIT, GX_SENS_OK, GX_SENS_ERROR };

enum GxAiState : uint8_t { GX_AI_LEARNING = 0, GX_AI_STABLE, GX_AI_RISING, GX_AI_FALLING, GX_AI_VENTILATE };

struct GxModel {
  // sensors
  uint8_t shtSt, scdSt, sgpSt;
  bool sgp41;  // true = SGP41 (VOC + NOx), false = SGP40 (VOC)
  uint8_t foundAddr[12];
  uint8_t foundN;
  int sda, scl;

  // live values (use *Valid flags)
  bool tValid, rhValid, co2Valid, vocValid, noxValid;
  float tC, rh, co2, voc, nox;

  // animated values shown on screen (eased toward the live values)
  float tShow, rhShow, co2Show, vocShow;

  // session min / max
  float tMin, tMax, rhMin, rhMax;

  // derived
  float dewC, feelsC;

  // trends ("AI" = least-squares trend + prediction interval)
  uint8_t aiState;
  int aiEtaMin;          // minutes until 1000 ppm (when rising), else -1
  float aiSlopePerMin;   // ppm / minute
  GxFit aiFit;           // CO2 fit (sample units)
  bool aiFitValid;
  float tTrend10;        // degC per 10 minutes
  bool tTrendValid;

  // history (5 s period)
  GxSeries hT, hRH, hCO2, hVOC;

  // misc
  uint32_t uptimeS;
  float pulse;           // 0..1 breathing animation for the LIVE dot
  uint8_t page, pageCount;
  int vocWarmupS;        // > 0: VOC index still initialising
  bool vocSettling;      // first ~2 minutes after the warm-up: index still adapting
  bool thFromScd;        // T/RH shown from the SCD41 because no SHT45 answers
  uint32_t heapKB, psramKB;
  bool demo;
};

static inline void gxModelInit(GxModel& m) {
  memset(&m, 0, sizeof(m));
  m.sda = m.scl = -1;
  m.aiEtaMin = -1;
  m.pageCount = 3;
  m.tMin = m.rhMin = 1e9f;
  m.tMax = m.rhMax = -1e9f;
}

// Magnus formula (Sonntag 1990 coefficients), valid about -45..60 C
static inline float gxDewPoint(float tC, float rh) {
  if (rh < 0.5f) rh = 0.5f;
  const float a = 17.62f, b = 243.12f;
  float g = logf(rh / 100.f) + a * tC / (b + tC);
  return b * g / (a - g);
}

// NOAA heat index (Rothfusz regression with adjustments), returns degC
static inline float gxHeatIndex(float tC, float rh) {
  float T = tC * 9.f / 5.f + 32.f;
  float hi = 0.5f * (T + 61.f + (T - 68.f) * 1.2f + rh * 0.094f);
  if ((hi + T) * 0.5f >= 80.f) {
    hi = -42.379f + 2.04901523f * T + 10.14333127f * rh - 0.22475541f * T * rh - 0.00683783f * T * T -
         0.05481717f * rh * rh + 0.00122874f * T * T * rh + 0.00085282f * T * rh * rh -
         0.00000199f * T * T * rh * rh;
    if (rh < 13.f && T >= 80.f && T <= 112.f) hi -= ((13.f - rh) / 4.f) * sqrtf((17.f - fabsf(T - 95.f)) / 17.f);
    else if (rh > 85.f && T >= 80.f && T <= 87.f) hi += ((rh - 85.f) / 10.f) * ((87.f - T) / 5.f);
  }
  return (hi - 32.f) * 5.f / 9.f;
}

// Recompute trends from history (call after each history push)
static inline void gxModelUpdateTrends(GxModel& m) {
  // CO2: last 5 minutes (60 samples), need >= 1 minute of data
  m.aiFitValid = gxFitLast(m.hCO2, 60, m.aiFit) && m.aiFit.n >= 12;
  m.aiEtaMin = -1;
  if (!m.aiFitValid) {
    m.aiState = GX_AI_LEARNING;
  } else {
    float perMin = m.aiFit.slope * (60.f / GX_HIST_PERIOD_S);
    m.aiSlopePerMin = perMin;
    float now = m.aiFit.at((float)(m.aiFit.n - 1));
    if (now >= 1000.f) {
      m.aiState = GX_AI_VENTILATE;
    } else if (perMin > 2.f) {
      m.aiState = GX_AI_RISING;
      float eta = (1000.f - now) / perMin;
      if (eta <= 180.f) m.aiEtaMin = (int)(eta + 0.5f);
    } else if (perMin < -2.f) {
      m.aiState = GX_AI_FALLING;
    } else {
      m.aiState = GX_AI_STABLE;
    }
  }
  GxFit ft;
  m.tTrendValid = gxFitLast(m.hT, 120, ft) && ft.n >= 24;  // >= 2 minutes of data
  if (m.tTrendValid) m.tTrend10 = ft.slope * (600.f / GX_HIST_PERIOD_S);
}

// -----------------------------------------------------------------------------
// Palette
// -----------------------------------------------------------------------------
#define GX_COL_TEXT GX_RGB(236, 238, 255)
#define GX_COL_MUTED GX_RGB(150, 158, 205)
#define GX_COL_FAINT GX_RGB(110, 116, 165)
#define GX_COL_OK GX_RGB(56, 232, 186)
#define GX_COL_WARN GX_RGB(255, 196, 92)
#define GX_COL_BAD GX_RGB(255, 96, 128)
#define GX_COL_TEMP GX_RGB(255, 150, 112)
#define GX_COL_TEMP2 GX_RGB(255, 96, 160)
#define GX_COL_RH GX_RGB(60, 196, 255)
#define GX_COL_RH2 GX_RGB(110, 130, 255)
#define GX_COL_VOC GX_RGB(178, 132, 255)
#define GX_COL_VOC2 GX_RGB(255, 120, 220)

static inline GxRGB gxGradCo2(float t) {
  static const GxRGB s[] = {GX_RGB(30, 230, 190), GX_RGB(64, 196, 255), GX_RGB(150, 124, 255), GX_RGB(255, 110, 190),
                            GX_RGB(255, 84, 96)};
  return gxGrad(s, 5, t);
}

static inline GxRGB gxCo2Color(float ppm) { return gxGradCo2((ppm - 400.f) / 1600.f); }

static inline const char* gxCo2Label(float ppm) {
  if (ppm < 600.f) return "EXCELLENT";
  if (ppm < 800.f) return "GOOD";
  if (ppm < 1000.f) return "FAIR";
  if (ppm < 1500.f) return "POOR";
  return "VENTILATE";
}

static inline const char* gxVocLabel(float idx) {
  if (idx < 80.f) return "cleaner than usual";
  if (idx <= 150.f) return "typical";
  if (idx <= 250.f) return "elevated";
  return "high";
}

static inline void gxFmtTime(char* out, size_t n, uint32_t s) {
  unsigned h = (unsigned)(s / 3600U), mi = (unsigned)((s / 60U) % 60U), se = (unsigned)(s % 60U);
  snprintf(out, n, "%02u:%02u:%02u", h % 100U, mi, se);
}

// -----------------------------------------------------------------------------
// Layout (320 x 170)
// -----------------------------------------------------------------------------
static const GxRect kGxHeader = {0, 0, 320, 24};
static const GxRect kGxCo2Card = {6, 27, 128, 138};
static const GxRect kGxCardT = {140, 27, 174, 42};
static const GxRect kGxCardRH = {140, 75, 174, 42};
static const GxRect kGxCardVOC = {140, 123, 174, 42};
static const GxRect kGxBigCard = {6, 27, 308, 138};
static const GxRect kGxFull = {0, 0, 320, 170};

// 4-point "AI" sparkle
static inline void gxDrawSparkle(GxCanvas& cv, float x, float y, float r, GxRGB c) {
  float w = r * 0.28f;
  gxGlow(cv, x, y, r * 1.6f, c, 50);
  gxTriangle(cv, x - w, y, x + w, y, x, y - r, c, 240);
  gxTriangle(cv, x - w, y, x + w, y, x, y + r, c, 240);
  gxTriangle(cv, x, y - w, x, y + w, x - r, y, c, 240);
  gxTriangle(cv, x, y - w, x, y + w, x + r, y, c, 240);
}

// -----------------------------------------------------------------------------
// Header: title, LIVE pulse + uptime, page dots
// -----------------------------------------------------------------------------
static inline void gxDrawHeader(GxCanvas& cv, const GxModel& m, GxRect r) {
  (void)r;
  int w = gxText(cv, &gxFontTitle, 10, 17, "ATMOS", GX_RGB(214, 204, 255), 255, 3, 0, GX_RGB(120, 222, 255));
  const char* sub = "AIR  OBSERVATORY";
  int subX = 10 + w + 8, subEnd = subX + gxTextWidth(&gxFontLabel, sub, 1);

  // status
  bool any = (m.shtSt == GX_SENS_OK) || (m.scdSt == GX_SENS_OK) || (m.sgpSt == GX_SENS_OK);
  bool all = (m.shtSt == GX_SENS_OK) && (m.scdSt == GX_SENS_OK) && (m.sgpSt == GX_SENS_OK);
  GxRGB sc = m.demo ? GX_COL_VOC : (all ? GX_COL_OK : (any ? GX_COL_WARN : GX_COL_BAD));
  const char* st = m.demo ? "DEMO" : (any ? "LIVE" : "OFFLINE");
  char up[16];
  gxFmtTime(up, sizeof(up), m.uptimeS);
  int upW = gxTextWidth(&gxFontSmall, up);
  int stW = gxTextWidth(&gxFontLabel, st, 1);
  int xr = 280;
  gxText(cv, &gxFontSmall, xr, 16, up, GX_COL_MUTED, 255, 0, 2);
  int xs = xr - upW - 8 - stW;
  gxText(cv, &gxFontLabel, xs, 16, st, sc, 255, 1);
  float dotX = (float)xs - 8.f, dotY = 12.5f;
  if (subEnd < (int)dotX - 7) gxText(cv, &gxFontLabel, subX, 16, sub, GX_COL_FAINT, 255, 1);  // only if it fits
  float p = 0.5f - 0.5f * cosf(m.pulse * 6.2831853f);
  gxGlow(cv, dotX, dotY, 5.f + 4.f * p, sc, (int)(70.f + 90.f * p));
  gxDisc(cv, dotX, dotY, 2.4f, sc, 255);

  // page dots
  for (int i = 0; i < m.pageCount; i++) {
    float px = 293.f + (float)i * 9.f;
    if (i == m.page) {
      gxLine(cv, px - 2.f, 12.5f, px + 2.f, 12.5f, 4.f, GX_RGB(230, 232, 255), 255);
    } else {
      gxDisc(cv, px, 12.5f, 1.8f, GX_COL_FAINT, 200);
    }
  }
  // hairline with soft fade at both ends
  for (int x = 8; x < 312; x++) {
    float t = (float)(x - 8) / 304.f;
    float f = sinf(t * 3.14159265f);
    gxBlend(cv, x, 23, gxLerp(GX_RGB(150, 120, 255), GX_RGB(80, 200, 255), t), (int)(70.f * f));
  }
}

// -----------------------------------------------------------------------------
// CO2 hero card with ring gauge
// -----------------------------------------------------------------------------
static inline void gxDrawCo2Card(GxCanvas& cv, const GxModel& m, GxRect r) {
  bool ok = m.co2Valid;
  float ppm = m.co2Show;
  GxRGB col = ok ? gxCo2Color(ppm) : GX_COL_FAINT;
  gxGlassCard(cv, r, 12.f, col, ok ? 46 : 0);

  int lx = r.x + 12, ly = r.y + 17;
  int w = gxText(cv, &gxFontLabel, lx, ly, "CO", GX_COL_MUTED, 255, 1);
  gxText(cv, &gxFontLabel, lx + w + 1, ly + 3, "2", GX_COL_MUTED, 220);
  gxText(cv, &gxFontLabel, r.x + r.w - 12, ly, "PPM", GX_COL_FAINT, 255, 1, 2);

  float cx = (float)r.x + (float)r.w * 0.5f, cy = (float)r.y + 70.f;
  float frac = ok ? (ppm - 400.f) / 1600.f : 0.f;
  if (ok) gxGlow(cv, cx, cy, 40.f, col, 26);
  gxRing(cv, cx, cy, 45.f, 8.f, 135.f, 270.f, frac, gxGradCo2, GX_RGB(120, 130, 200), 46, 5.f, 70);

  char buf[16];
  if (ok) {
    snprintf(buf, sizeof(buf), "%d", (int)(ppm + 0.5f));
    gxText(cv, &gxFontHero, (int)cx, (int)cy + 11, buf, GX_COL_TEXT, 255, -1, 1);
    // AI trend under the number (kept inside the ring opening)
    char tb[20];
    if (!m.aiFitValid) {
      gxText(cv, &gxFontSmall, (int)cx, (int)cy + 26, "learning", GX_COL_FAINT, 255, 0, 1);
    } else if (fabsf(m.aiSlopePerMin) < 2.f) {
      gxText(cv, &gxFontSmall, (int)cx, (int)cy + 26, "steady", GX_COL_FAINT, 255, 0, 1);
    } else {
      bool up = m.aiSlopePerMin > 0.f;
      snprintf(tb, sizeof(tb), "%+d/min", (int)lroundf(m.aiSlopePerMin));
      int tw = gxTextWidth(&gxFontSmall, tb);
      int tx = (int)cx - (tw + 9) / 2;
      float ax = (float)tx + 3.f, ay = cy + 22.f;
      GxRGB ac = up ? GX_COL_WARN : GX_COL_OK;
      if (up) gxTriangle(cv, ax - 3.f, ay + 2.2f, ax + 3.f, ay + 2.2f, ax, ay - 3.f, ac, 235);
      else gxTriangle(cv, ax - 3.f, ay - 2.2f, ax + 3.f, ay - 2.2f, ax, ay + 3.f, ac, 235);
      gxText(cv, &gxFontSmall, tx + 9, (int)cy + 26, tb, GX_COL_MUTED);
    }
    const char* lab = gxCo2Label(ppm);
    int lw = gxTextWidth(&gxFontLabel, lab, 2);
    int bx = (int)cx - (lw + 10) / 2;
    gxDisc(cv, (float)bx + 2.5f, (float)(r.y + r.h - 13) - 3.5f, 2.6f, col, 255);
    gxText(cv, &gxFontLabel, bx + 10, r.y + r.h - 13, lab, col, 255, 2);
  } else {
    gxText(cv, &gxFontHero, (int)cx, (int)cy + 11, "--", GX_COL_FAINT, 255, 0, 1);
    const char* msg = (m.scdSt == GX_SENS_ABSENT) ? "NOT FOUND" : "WARMING UP";
    gxText(cv, &gxFontLabel, (int)cx, r.y + r.h - 13, msg, GX_COL_WARN, 255, 2, 1);
  }
}

// -----------------------------------------------------------------------------
// Metric cards (temperature / humidity / VOC) with sparkline background
// -----------------------------------------------------------------------------
enum { GX_CARD_TEMP = 0, GX_CARD_RH = 1, GX_CARD_VOC = 2 };

static inline void gxDrawMetricCard(GxCanvas& cv, const GxModel& m, GxRect r, int kind) {
  const GxSeries* hs;
  GxRGB c1, c2;
  const char* label;
  bool valid;
  float show;
  float minSpan;
  switch (kind) {
    case GX_CARD_TEMP: hs = &m.hT; c1 = GX_COL_TEMP; c2 = GX_COL_TEMP2; label = "TEMPERATURE"; valid = m.tValid; show = m.tShow; minSpan = 1.0f; break;
    case GX_CARD_RH: hs = &m.hRH; c1 = GX_COL_RH; c2 = GX_COL_RH2; label = "HUMIDITY"; valid = m.rhValid; show = m.rhShow; minSpan = 4.0f; break;
    default: hs = &m.hVOC; c1 = GX_COL_VOC; c2 = GX_COL_VOC2; label = "VOC INDEX"; valid = m.vocValid; show = m.vocShow; minSpan = 20.f; break;
  }
  gxGlassCard(cv, r, 10.f, c1, valid ? 30 : 0);

  // sparkline (behind the text)
  if (hs->n >= 2) {
    float lo, hi;
    hs->range(lo, hi);
    float mid = 0.5f * (lo + hi), span = hi - lo;
    if (span < minSpan) span = minSpan;
    lo = mid - span * 0.6f;
    hi = mid + span * 0.6f;
    GxRect pr = {(int16_t)(r.x + 8), (int16_t)(r.y + 17), (int16_t)(r.w - 16), (int16_t)(r.h - 22)};
    GxPlotStyle st = {c1, c2, 1.2f, 30, 0, 105, false};
    gxPlot(cv, pr, hs->v, hs->n, GX_HIST, lo, hi, st);
  }

  gxText(cv, &gxFontLabel, r.x + 10, r.y + 14, label, GX_COL_MUTED, 255, 1);

  char vb[16], sb[40];
  const char* unit = "";
  sb[0] = 0;
  if (!valid) {
    snprintf(vb, sizeof(vb), "--");
  } else if (kind == GX_CARD_TEMP) {
    snprintf(vb, sizeof(vb), "%.1f", (double)show);
    unit = GX_DEG "C";
    snprintf(sb, sizeof(sb), "feels %.1f" GX_DEG, (double)m.feelsC);
  } else if (kind == GX_CARD_RH) {
    snprintf(vb, sizeof(vb), "%.1f", (double)show);
    unit = "%";
    snprintf(sb, sizeof(sb), "dew point %.1f" GX_DEG, (double)m.dewC);
  } else {
    snprintf(vb, sizeof(vb), "%d", (int)(show + 0.5f));
    if (m.sgp41 && m.noxValid) snprintf(sb, sizeof(sb), "%s  NOx %d", gxVocLabel(show), (int)(m.nox + 0.5f));
    else snprintf(sb, sizeof(sb), "%s", gxVocLabel(show));
  }
  if (valid && kind == GX_CARD_VOC && m.vocSettling) snprintf(sb, sizeof(sb), "calibrating...");
  if (!valid && kind == GX_CARD_VOC && m.sgpSt != GX_SENS_ABSENT && m.vocWarmupS > 0) {
    snprintf(sb, sizeof(sb), "learning baseline %ds", m.vocWarmupS);
  } else if (!valid) {
    bool absent = (kind == GX_CARD_VOC) ? (m.sgpSt == GX_SENS_ABSENT) : (m.shtSt == GX_SENS_ABSENT && m.scdSt == GX_SENS_ABSENT);
    snprintf(sb, sizeof(sb), "%s", absent ? "sensor not found" : "waiting for data");
  }

  int xr = r.x + r.w - 10, yb = r.y + 31;
  int uw = unit[0] ? gxText(cv, &gxFontSmall, xr, yb, unit, GX_COL_MUTED, 255, 0, 2) : 0;
  gxText(cv, &gxFontValue, xr - uw - (uw ? 2 : 0), yb, vb, valid ? GX_COL_TEXT : GX_COL_FAINT, 255, 0, 2);

  // secondary line with optional trend arrow (temperature)
  int sx = r.x + 10, sy = r.y + 32;
  if (valid && kind == GX_CARD_TEMP && m.tTrendValid && fabsf(m.tTrend10) >= 0.1f) {
    bool up = m.tTrend10 > 0.f;
    float ax = (float)sx + 3.5f, ay = (float)sy - 4.f;
    if (up) gxTriangle(cv, ax - 3.5f, ay + 2.5f, ax + 3.5f, ay + 2.5f, ax, ay - 3.5f, c1, 230);
    else gxTriangle(cv, ax - 3.5f, ay - 2.5f, ax + 3.5f, ay - 2.5f, ax, ay + 3.5f, GX_COL_RH, 230);
    sx += 10;
  }
  if (sb[0]) gxText(cv, &gxFontSmall, sx, sy, sb, GX_COL_FAINT);
}

// -----------------------------------------------------------------------------
// Trends page: CO2 history + AI forecast cone, temperature/humidity lines
// -----------------------------------------------------------------------------
static inline void gxDrawTrends(GxCanvas& cv, const GxModel& m, GxRect r) {
  gxGlassCard(cv, r, 12.f, GX_RGB(110, 120, 255), 26);
  int lx = r.x + 12, ly = r.y + 15;
  int w = gxText(cv, &gxFontLabel, lx, ly, "CO", GX_COL_MUTED, 255, 1);
  gxText(cv, &gxFontLabel, lx + w + 1, ly + 3, "2", GX_COL_MUTED, 220);
  gxText(cv, &gxFontLabel, lx + w + 12, ly, "TREND  15 MIN", GX_COL_MUTED, 255, 1);

  // AI message (top right)
  char msg[48];
  GxRGB mc = GX_COL_MUTED;
  switch (m.aiState) {
    case GX_AI_RISING:
      if (m.aiEtaMin >= 0) snprintf(msg, sizeof(msg), "1000 ppm in ~%d min", m.aiEtaMin);
      else snprintf(msg, sizeof(msg), "rising %+.0f ppm/min", (double)m.aiSlopePerMin);
      mc = GX_COL_WARN;
      break;
    case GX_AI_FALLING: snprintf(msg, sizeof(msg), "improving %.0f ppm/min", (double)m.aiSlopePerMin); mc = GX_COL_OK; break;
    case GX_AI_VENTILATE: snprintf(msg, sizeof(msg), "open a window now"); mc = GX_COL_BAD; break;
    case GX_AI_STABLE: snprintf(msg, sizeof(msg), "stable"); mc = GX_COL_OK; break;
    default: snprintf(msg, sizeof(msg), "learning trend..."); break;
  }
  int mw = gxText(cv, &gxFontSmall, r.x + r.w - 12, ly + 1, msg, mc, 255, 0, 2);
  int aiX = r.x + r.w - 12 - mw - 8;
  gxText(cv, &gxFontLabel, aiX, ly, "AI", GX_RGB(200, 180, 255), 255, 1, 2, GX_RGB(120, 220, 255));
  // sparkle icon
  float sxp = (float)(aiX - gxTextWidth(&gxFontLabel, "AI", 1) - 8), syp = (float)ly - 4.f;
  gxDrawSparkle(cv, sxp, syp, 4.6f, GX_RGB(206, 196, 255));

  // ---- CO2 plot ----
  GxRect pl = {(int16_t)(r.x + 34), (int16_t)(r.y + 24), (int16_t)(r.w - 34 - 52), 58};
  float lo = 400.f, hi = 1100.f;
  if (m.hCO2.n > 0) {
    float a, b;
    m.hCO2.range(a, b);
    if (a - 40.f < lo) lo = floorf((a - 40.f) / 100.f) * 100.f;
    if (b + 60.f > hi) hi = ceilf((b + 60.f) / 100.f) * 100.f;
  }
  // grid + labels
  for (int i = 0; i <= 2; i++) {
    float v = lo + (hi - lo) * (float)i / 2.f;
    int y = pl.y + pl.h - (int)((float)pl.h * (float)i / 2.f + 0.5f);
    gxHLine(cv, pl.x, pl.x + pl.w + 46, y, GX_RGB(140, 150, 220), 26, 2, 3);
    char t[8];
    snprintf(t, sizeof(t), "%d", (int)v);
    gxText(cv, &gxFontSmall, pl.x - 5, y + 4, t, GX_COL_FAINT, 255, 0, 2);
  }
  // 1000 ppm threshold
  if (1000.f > lo && 1000.f < hi) {
    int y = pl.y + pl.h - (int)((1000.f - lo) / (hi - lo) * (float)pl.h + 0.5f);
    gxHLine(cv, pl.x, pl.x + pl.w + 46, y, GX_COL_BAD, 110, 4, 3);
  }
  // forecast zone
  int fx0 = pl.x + pl.w + 1, fx1 = pl.x + pl.w + 46;
  for (int y = pl.y; y < pl.y + pl.h; y++) gxBlend(cv, fx0, y, GX_RGB(180, 170, 255), ((y >> 1) & 1) ? 60 : 0);
  gxText(cv, &gxFontSmall, (fx0 + fx1) / 2, pl.y + pl.h + 12, "next", GX_COL_FAINT, 255, 0, 1);
  if (m.aiFitValid && m.hCO2.n > 0) {
    const GxFit& f = m.aiFit;
    float dxs = (float)pl.w / (float)(GX_HIST - 1);
    float ky = (float)pl.h / (hi - lo);
    float yb = (float)(pl.y + pl.h);
    float uNow = (float)(f.n - 1);
    float offset = m.hCO2.v[m.hCO2.n - 1] - f.at(uNow);  // anchor the cone at the last sample
    GxRGB cc = gxCo2Color(m.hCO2.v[m.hCO2.n - 1]);
    for (int x = fx0; x < fx1; x++) {
      float k = ((float)x + 0.5f - (float)fx0) / dxs;  // samples ahead
      float u = uNow + k;
      float mean = f.at(u) + offset * (1.f - k / ((float)(fx1 - fx0) / dxs));
      float se = f.sigma * sqrtf(1.f + 1.f / (float)f.n + (u - f.meanX) * (u - f.meanX) / f.sxx);
      float half = 1.96f * se;
      float y0 = yb - (mean + half - lo) * ky, y1 = yb - (mean - half - lo) * ky;
      float yc = yb - (mean - lo) * ky;
      float fade = 1.f - k / ((float)(fx1 - fx0) / dxs) * 0.6f;
      for (int y = (int)floorf(y0); y <= (int)ceilf(y1); y++) {
        if (y < pl.y - 2 || y > pl.y + pl.h + 1) continue;
        float cov = gxClampf(fminf((float)y + 1.f - y0, y1 - (float)y), 0.f, 1.f);
        gxBlend(cv, x, y, cc, (int)(42.f * cov * fade));
      }
      if (((x - fx0) / 3) % 2 == 0) {
        for (int y = (int)floorf(yc - 1.5f); y <= (int)ceilf(yc + 1.5f); y++) {
          float d = fabsf((float)y + 0.5f - yc) - 0.6f;
          if (y >= pl.y - 2 && y <= pl.y + pl.h + 1) gxBlend(cv, x, y, cc, gxCovA(0.5f - d, (int)(220.f * fade)));
        }
      }
    }
  }
  if (m.hCO2.n > 0) {
    GxRGB cNow = gxCo2Color(m.hCO2.v[m.hCO2.n - 1]);
    GxPlotStyle st = {GX_RGB(64, 196, 255), cNow, 2.0f, 70, 46, 255, true};
    gxPlot(cv, pl, m.hCO2.v, m.hCO2.n, GX_HIST, lo, hi, st);
  } else {
    gxText(cv, &gxFontSmall, pl.x + pl.w / 2, pl.y + pl.h / 2 + 4, "collecting data...", GX_COL_FAINT, 255, 0, 1);
  }
  gxText(cv, &gxFontSmall, pl.x, pl.y + pl.h + 12, "-15 min", GX_COL_FAINT);
  gxText(cv, &gxFontSmall, pl.x + pl.w, pl.y + pl.h + 12, "now", GX_COL_FAINT, 255, 0, 2);

  // ---- temperature + humidity ----
  GxRect p2 = {(int16_t)(r.x + 34), (int16_t)(r.y + 102), (int16_t)(r.w - 34 - 52), 28};
  gxText(cv, &gxFontLabel, r.x + 12, p2.y + 12, "T", GX_COL_TEMP, 255, 1);
  gxText(cv, &gxFontLabel, r.x + 12, p2.y + 26, "RH", GX_COL_RH, 255, 1);
  if (m.hT.n >= 2) {
    float a, b;
    m.hT.range(a, b);
    float mid = 0.5f * (a + b), sp = fmaxf(b - a, 1.f);
    GxPlotStyle st = {GX_COL_TEMP, GX_COL_TEMP2, 1.6f, 0, 34, 255, true};
    gxPlot(cv, p2, m.hT.v, m.hT.n, GX_HIST, mid - sp * 0.65f, mid + sp * 0.65f, st);
  }
  if (m.hRH.n >= 2) {
    float a, b;
    m.hRH.range(a, b);
    float mid = 0.5f * (a + b), sp = fmaxf(b - a, 4.f);
    GxPlotStyle st = {GX_COL_RH, GX_COL_RH2, 1.6f, 0, 34, 255, true};
    gxPlot(cv, p2, m.hRH.v, m.hRH.n, GX_HIST, mid - sp * 0.65f, mid + sp * 0.65f, st);
  }
  char vb[24];
  int vx = r.x + r.w - 12;
  if (m.tValid) {
    snprintf(vb, sizeof(vb), "%.1f" GX_DEG, (double)m.tShow);
    gxText(cv, &gxFontSmall, vx, p2.y + 12, vb, GX_COL_TEMP, 255, 0, 2);
  }
  if (m.rhValid) {
    snprintf(vb, sizeof(vb), "%.0f%%", (double)m.rhShow);
    gxText(cv, &gxFontSmall, vx, p2.y + 26, vb, GX_COL_RH, 255, 0, 2);
  }
}

// -----------------------------------------------------------------------------
// System page: I2C diagnostics (proves the wiring), memory, uptime
// -----------------------------------------------------------------------------
static inline void gxStatusChip(GxCanvas& cv, int x, int yb, uint8_t st) {
  float cx = (float)x + 5.f, cy = (float)yb - 4.f;
  if (st == GX_SENS_OK) {
    gxGlow(cv, cx, cy, 8.f, GX_COL_OK, 60);
    gxLine(cv, cx - 3.2f, cy + 0.2f, cx - 0.9f, cy + 2.6f, 1.6f, GX_COL_OK, 255);
    gxLine(cv, cx - 0.9f, cy + 2.6f, cx + 3.6f, cy - 2.8f, 1.6f, GX_COL_OK, 255);
  } else if (st == GX_SENS_INIT) {
    gxDisc(cv, cx, cy, 3.f, GX_COL_WARN, 255);
  } else {
    gxLine(cv, cx - 2.8f, cy - 2.8f, cx + 2.8f, cy + 2.8f, 1.6f, GX_COL_BAD, 255);
    gxLine(cv, cx - 2.8f, cy + 2.8f, cx + 2.8f, cy - 2.8f, 1.6f, GX_COL_BAD, 255);
  }
}

static inline void gxDrawSystem(GxCanvas& cv, const GxModel& m, GxRect r) {
  gxGlassCard(cv, r, 12.f, GX_RGB(90, 200, 255), 22);
  int x0 = r.x + 12, xv = r.x + 92, y = r.y + 17;
  char b[64];
  gxText(cv, &gxFontLabel, x0, y, "I2C BUS", GX_COL_MUTED, 255, 1);
  if (m.sda >= 0) snprintf(b, sizeof(b), "SDA GPIO%d  SCL GPIO%d  100 kHz", m.sda, m.scl);
  else snprintf(b, sizeof(b), "no sensor answered - check the cable");
  gxText(cv, &gxFontSmall, xv, y, b, m.sda >= 0 ? GX_COL_TEXT : GX_COL_BAD);

  struct Row {
    const char* name;
    const char* addr;
    uint8_t st;
    const char* what;
  } rows[3] = {
      {"SHT45", "0x44", m.shtSt, "temperature + humidity"},
      {"SCD41", "0x62", m.scdSt, "CO2 photoacoustic NDIR"},
      {m.sgp41 ? "SGP41" : "SGP4x", "0x59", m.sgpSt, m.sgp41 ? "VOC + NOx index" : "VOC index"},
  };
  for (int i = 0; i < 3; i++) {
    y += 19;
    gxStatusChip(cv, x0, y, rows[i].st);
    gxText(cv, &gxFontLabel, x0 + 15, y, rows[i].name, GX_COL_TEXT, 255, 1);
    gxText(cv, &gxFontSmall, xv, y, rows[i].addr, GX_COL_MUTED);
    const char* what = rows[i].what;
    if (rows[i].st == GX_SENS_ABSENT) what = (i == 0 && m.thFromScd) ? "not found - using SCD41 T/RH" : "not found";
    else if (rows[i].st == GX_SENS_ERROR) what = "read error (retrying)";
    else if (i == 2 && m.vocWarmupS > 0) what = "learning VOC baseline";
    gxText(cv, &gxFontSmall, xv + 34, y, what, rows[i].st == GX_SENS_OK ? GX_COL_FAINT : GX_COL_WARN);
  }
  // other devices on the bus
  y += 19;
  gxText(cv, &gxFontLabel, x0, y, "FOUND", GX_COL_MUTED, 255, 1);
  int px = xv;
  if (m.foundN == 0) gxText(cv, &gxFontSmall, px, y, "-", GX_COL_FAINT);
  for (int i = 0; i < m.foundN && i < 12; i++) {
    snprintf(b, sizeof(b), "0x%02X", m.foundAddr[i]);
    px += gxText(cv, &gxFontSmall, px, y, b, GX_COL_TEXT) + 8;
  }
  y += 19;
  char up[16];
  gxFmtTime(up, sizeof(up), m.uptimeS);
  gxText(cv, &gxFontLabel, x0, y, "SYSTEM", GX_COL_MUTED, 255, 1);
  if (m.psramKB > 0) snprintf(b, sizeof(b), "up %s   RAM %uK   PSRAM %.1fM", up, (unsigned)m.heapKB, (double)m.psramKB / 1024.0);
  else snprintf(b, sizeof(b), "up %s   RAM %uK free", up, (unsigned)m.heapKB);
  gxText(cv, &gxFontSmall, xv, y, b, GX_COL_TEXT);
  y += 19;
  gxText(cv, &gxFontLabel, x0, y, "BUTTONS", GX_COL_MUTED, 255, 1);
  gxText(cv, &gxFontSmall, xv, y, "IO14 next page    IO0 previous", GX_COL_FAINT);
}

// -----------------------------------------------------------------------------
// Boot splash
// -----------------------------------------------------------------------------
static inline void gxDrawSplash(GxCanvas& cv, const char* line, float progress) {
  float cx = 160.f, cy = 74.f;
  gxGlow(cv, cx, cy, 70.f, GX_RGB(110, 80, 255), 40);
  gxText(cv, &gxFontHero, (int)cx, (int)cy + 10, "ATMOS", GX_RGB(225, 215, 255), 255, 6, 1, GX_RGB(110, 220, 255));
  gxText(cv, &gxFontLabel, (int)cx, (int)cy + 30, "AIR  OBSERVATORY", GX_COL_MUTED, 255, 3, 1);
  // progress line
  float x0 = 100.f, x1 = 220.f, y = 136.f;
  gxLine(cv, x0, y, x1, y, 2.f, GX_RGB(120, 130, 200), 60);
  float xp = x0 + (x1 - x0) * gxClampf(progress, 0.f, 1.f);
  if (xp > x0 + 1.f) {
    gxLine(cv, x0, y, xp, y, 2.f, GX_RGB(140, 200, 255), 255);
    gxGlow(cv, xp, y, 8.f, GX_RGB(140, 200, 255), 120);
  }
  gxText(cv, &gxFontSmall, (int)cx, 156, line, GX_COL_FAINT, 255, 0, 1);
}

// -----------------------------------------------------------------------------
// Band renderer: composes a screen region band by band in a scratch buffer
// -----------------------------------------------------------------------------
typedef void (*GxDrawFn)(GxCanvas& cv, const void* ctx, GxRect r);

static GxRGB* g_gxScratch = NULL;
static size_t g_gxScratchPx = 0;

// Band buffer: 48 rows in fast RAM, smaller if memory is tight, PSRAM last.
static inline bool gxRendererInit() {
  static const size_t tries[] = {(size_t)GX_SCREEN_W * 48, (size_t)GX_SCREEN_W * 24, (size_t)GX_SCREEN_W * 8};
  for (unsigned i = 0; i < sizeof(tries) / sizeof(tries[0]) && !g_gxScratch; i++) {
    g_gxScratch = (GxRGB*)gxAllocScratch(tries[i] * sizeof(GxRGB));
    if (g_gxScratch) g_gxScratchPx = tries[i];
  }
  if (!g_gxScratch) {
    g_gxScratch = (GxRGB*)gxAllocLarge((size_t)GX_SCREEN_W * 48 * sizeof(GxRGB));
    if (g_gxScratch) g_gxScratchPx = (size_t)GX_SCREEN_W * 48;
  }
  return g_gxScratch != NULL;
}

static inline void gxRender(GxRect r, GxDrawFn fn, const void* ctx) {
  if (!g_gxScratch || r.w <= 0 || r.h <= 0) return;
  int rows = (int)(g_gxScratchPx / (size_t)r.w);
  if (rows < 1) return;
  for (int y = r.y; y < r.y + r.h; y += rows) {
    int h = (r.y + r.h - y) < rows ? (r.y + r.h - y) : rows;
    GxCanvas cv = {r.x, (int16_t)y, r.w, (int16_t)h, g_gxScratch};
    gxFillSpace(cv);
    fn(cv, ctx, r);
    gxPresent(cv);
  }
}
