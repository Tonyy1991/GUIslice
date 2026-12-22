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

// One slot per GX_HIST_PERIOD_S. A period without a valid reading is stored as a
// gap (NaN), so the time axis stays true when a sensor drops out for a while.
static inline bool gxIsGap(float x) { return x != x; }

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
  void pushGap() {
    if (n > 0) push(NAN);  // nothing to keep in step with before the first reading
  }
  bool lastValid() const { return n > 0 && !gxIsGap(v[n - 1]); }
  // Range of the valid samples; returns how many there are.
  int range(float& lo, float& hi) const {
    int c = 0;
    lo = 1e30f;
    hi = -1e30f;
    for (int i = 0; i < n; i++) {
      if (gxIsGap(v[i])) continue;
      if (v[i] < lo) lo = v[i];
      if (v[i] > hi) hi = v[i];
      c++;
    }
    return c;
  }
};

// Ordinary least squares over the last `count` slots of a series (gaps skipped).
// x unit = one slot, x = 0 is the oldest slot used.
struct GxFit {
  float slope;      // value per slot
  float intercept;  // value at x = 0
  float sigma;      // residual standard deviation
  float slopeSe;    // standard error of the slope (widened for correlated residuals)
  float meanX, sxx;
  float xLast;      // x of the newest slot
  int n;            // number of valid samples used
  float at(float x) const { return intercept + slope * x; }
};

static inline bool gxFitLast(const GxSeries& s, int count, GxFit& f) {
  int slots = s.n < count ? s.n : count;
  const float* v = s.v + (s.n - slots);
  double sx = 0, sy = 0;
  int n = 0;
  for (int i = 0; i < slots; i++) {
    if (gxIsGap(v[i])) continue;
    sx += i;
    sy += v[i];
    n++;
  }
  if (n < 3) return false;
  double mx = sx / n, my = sy / n, sxx = 0, sxy = 0;
  for (int i = 0; i < slots; i++) {
    if (gxIsGap(v[i])) continue;
    sxx += (i - mx) * (i - mx);
    sxy += (i - mx) * (v[i] - my);
  }
  if (sxx <= 0) return false;
  double b = sxy / sxx, a = my - b * mx;
  double ss = 0, sc = 0, prev = 0;
  bool havePrev = false;
  for (int i = 0; i < slots; i++) {
    if (gxIsGap(v[i])) {
      havePrev = false;
      continue;
    }
    double r = v[i] - (a + b * i);
    ss += r * r;
    if (havePrev) sc += r * prev;
    prev = r;
    havePrev = true;
  }
  // Neighbouring samples are not independent (sensor filtering, slow air
  // mixing). With lag-1 autocorrelation rho the slope is less certain by
  // sqrt((1+rho)/(1-rho)).
  double rho = ss > 0 ? sc / ss : 0;
  if (rho < 0) rho = 0;
  if (rho > 0.8) rho = 0.8;
  f.slope = (float)b;
  f.intercept = (float)a;
  f.sigma = (float)sqrt(ss / (n - 2));
  f.slopeSe = (float)(f.sigma / sqrt(sxx) * sqrt((1 + rho) / (1 - rho)));
  f.meanX = (float)mx;
  f.sxx = (float)sxx;
  f.xLast = (float)(slots - 1);
  f.n = n;
  return true;
}

// -----------------------------------------------------------------------------
// Model
// -----------------------------------------------------------------------------
enum GxSensorState : uint8_t { GX_SENS_ABSENT = 0, GX_SENS_INIT, GX_SENS_OK, GX_SENS_ERROR };

enum GxAiState : uint8_t { GX_AI_LEARNING = 0, GX_AI_STABLE, GX_AI_RISING, GX_AI_FALLING, GX_AI_VENTILATE };

enum GxCloudState : uint8_t { GX_CLOUD_OFF = 0, GX_CLOUD_CONNECTING, GX_CLOUD_WIFI, GX_CLOUD_ONLINE, GX_CLOUD_ERROR };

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
  bool feelsValid;       // heat index only means something in warm air (>= ~27 C)

  // trends ("AI" = least-squares trend + significance test + prediction interval)
  uint8_t aiState;
  int aiEtaMin;          // minutes until 1000 ppm (when rising), else -1
  int8_t aiDir;          // -1 falling, 0 steady, +1 rising (statistically significant)
  float aiSlopePerMin;   // ppm / minute
  GxFit aiFit;           // CO2 fit the forecast is based on (slot units)
  bool aiFitValid;
  float tTrend10;        // degC per 10 minutes
  bool tTrendValid;

  // history (5 s period)
  GxSeries hT, hRH, hCO2, hVOC;

  // misc
  uint32_t uptimeS;
  float pulse;           // 0..1 breathing animation for the LIVE dot
  uint8_t page, pageCount;
  int vocWarmupS;        // > 0: seconds left of the VOC algorithm's 45 s start-up
  bool vocSettling;      // first ~2 minutes after the warm-up: index still adapting
  bool thFromScd;        // T/RH shown from the SCD41 because no SHT45 answers
  uint32_t heapKB, psramKB;
  uint8_t bgMode;        // background cache: 2 = PSRAM, 1 = compact (internal RAM), 0 = none
  uint8_t cloudSt;       // GxCloudState
  char cloudId[13];      // public id of the device dashboard
  bool demo;
};

static inline void gxModelInit(GxModel& m) {
  memset(&m, 0, sizeof(m));
  m.sda = m.scl = -1;
  m.aiEtaMin = -1;
  m.pageCount = 3;
  m.bgMode = 2;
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

// NOAA heat index: Rothfusz regression with adjustments (degC in, degC out).
// Only meaningful in warm air, see gxHeatIndexApplies().
static inline float gxHeatIndex(float tC, float rh) {
  float T = tC * 9.f / 5.f + 32.f;
  float hi = -42.379f + 2.04901523f * T + 10.14333127f * rh - 0.22475541f * T * rh - 0.00683783f * T * T -
             0.05481717f * rh * rh + 0.00122874f * T * T * rh + 0.00085282f * T * rh * rh -
             0.00000199f * T * T * rh * rh;
  if (rh < 13.f && T >= 80.f && T <= 112.f) hi -= ((13.f - rh) / 4.f) * sqrtf((17.f - fabsf(T - 95.f)) / 17.f);
  else if (rh > 85.f && T <= 87.f) hi += ((rh - 85.f) / 10.f) * ((87.f - fmaxf(T, 80.f)) / 5.f);  // held below 80 F: no step
  return (hi - 32.f) * 5.f / 9.f;
}

// NOAA switches from its simple formula to the regression when the average of
// the simple result and the air temperature reaches 80 F. The two formulas do
// not meet there (0.7 .. 1.3 C step), so "feels" is shown only on the regression
// side, with 1 F of hysteresis against flicker.
static inline bool gxHeatIndexApplies(float tC, float rh, bool wasOn) {
  float T = tC * 9.f / 5.f + 32.f;
  float simple = 0.5f * (T + 61.f + (T - 68.f) * 1.2f + rh * 0.094f);
  return (simple + T) * 0.5f >= (wasOn ? 79.f : 80.f);
}

// -----------------------------------------------------------------------------
// CO2 trend model (call after each history push)
//   - least squares over the last 5 minutes; a trend counts only if the slope is
//     more than GX_AI_K_SE standard errors away from zero and > 2 ppm/min
//   - a fit over the last 75 s takes over when the direction has just changed
//     (e.g. a window was opened while the 5 minute slope is still rising)
//   - thresholds and forecasts start from the measured value, not the fit line
// -----------------------------------------------------------------------------
#ifndef GX_AI_K_SE
#define GX_AI_K_SE 3.0f
#endif
#ifndef GX_AI_K_SE_FAST
#define GX_AI_K_SE_FAST 4.5f  // stricter: few samples
#endif
#define GX_AI_SLOTS 60       // 5 min
#define GX_AI_MIN_N 24       // 2 min of data before anything is said
#define GX_AI_FAST_SLOTS 15  // 75 s
#define GX_AI_FAST_MIN_N 10

static inline int gxFitDir(const GxFit& f, float minPerMin, float kSe) {
  float perMin = f.slope * (60.f / GX_HIST_PERIOD_S);
  if (fabsf(perMin) <= minPerMin || fabsf(f.slope) <= kSe * f.slopeSe) return 0;
  return perMin > 0.f ? 1 : -1;
}

static inline void gxModelUpdateTrends(GxModel& m) {
  m.aiEtaMin = -1;
  m.aiDir = 0;
  m.aiSlopePerMin = 0.f;
  m.aiState = GX_AI_LEARNING;
  // no forecast without a current reading (sensor lost, starting, in error)
  m.aiFitValid = m.co2Valid && m.hCO2.lastValid() && gxFitLast(m.hCO2, GX_AI_SLOTS, m.aiFit) && m.aiFit.n >= GX_AI_MIN_N;
  if (m.aiFitValid) {
    m.aiDir = (int8_t)gxFitDir(m.aiFit, 2.f, GX_AI_K_SE);
    GxFit fast;
    if (gxFitLast(m.hCO2, GX_AI_FAST_SLOTS, fast) && fast.n >= GX_AI_FAST_MIN_N) {
      int d = gxFitDir(fast, 6.f, GX_AI_K_SE_FAST);
      if (d != 0 && d != m.aiDir) {
        m.aiDir = (int8_t)d;
        m.aiFit = fast;
      }
    }
    m.aiSlopePerMin = m.aiFit.slope * (60.f / GX_HIST_PERIOD_S);
    float now = m.hCO2.v[m.hCO2.n - 1];  // measured
    if (m.aiDir < 0) {
      m.aiState = GX_AI_FALLING;
    } else if (now >= 1000.f) {
      m.aiState = GX_AI_VENTILATE;
    } else if (m.aiDir > 0) {
      m.aiState = GX_AI_RISING;
      float eta = (1000.f - now) / m.aiSlopePerMin;
      if (eta <= 180.f) m.aiEtaMin = eta < 1.f ? 1 : (int)ceilf(eta);
    } else {
      m.aiState = GX_AI_STABLE;
    }
  }
  GxFit ft;
  m.tTrendValid = m.tValid && m.hT.lastValid() && gxFitLast(m.hT, 120, ft) && ft.n >= 24;  // >= 2 minutes of data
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

// "hh:mm:ss" on the first day, then "5d 03:04"
static inline void gxFmtTime(char* out, size_t n, uint32_t s) {
  unsigned d = (unsigned)(s / 86400U), h = (unsigned)((s / 3600U) % 24U);
  unsigned mi = (unsigned)((s / 60U) % 60U), se = (unsigned)(s % 60U);
  if (d > 0) snprintf(out, n, "%ud %02u:%02u", d, h, mi);
  else snprintf(out, n, "%02u:%02u:%02u", h, mi, se);
}

// ppm with at most 4 digits: 850, 9999, 12.3k (the SCD41 reports up to 40000)
static inline void gxFmtPpm(char* out, size_t n, float ppm) {
  if (ppm < 9999.5f) snprintf(out, n, "%d", (int)(ppm + 0.5f));
  else snprintf(out, n, "%.1fk", (double)(ppm * 0.001f));
}

// signed ppm/min: +12, -840, +1.2k
static inline void gxFmtRate(char* out, size_t n, float perMin) {
  if (fabsf(perMin) < 999.5f) snprintf(out, n, "%+d", (int)lroundf(perMin));
  else snprintf(out, n, "%+.1fk", (double)(perMin * 0.001f));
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
    gxFmtPpm(buf, sizeof(buf), ppm);
    gxText(cv, &gxFontHero, (int)cx, (int)cy + 11, buf, GX_COL_TEXT, 255, -1, 1);
    // AI trend under the number (kept inside the ring opening)
    char tb[20];
    if (!m.aiFitValid) {
      gxText(cv, &gxFontSmall, (int)cx, (int)cy + 26, "learning", GX_COL_FAINT, 255, 0, 1);
    } else if (m.aiDir == 0) {
      gxText(cv, &gxFontSmall, (int)cx, (int)cy + 26, "steady", GX_COL_FAINT, 255, 0, 1);
    } else {
      bool up = m.aiDir > 0;
      gxFmtRate(tb, sizeof(tb) - 4, m.aiSlopePerMin);
      strcat(tb, "/min");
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
    const char* msg = (m.scdSt == GX_SENS_ABSENT) ? "NOT FOUND" : (m.scdSt == GX_SENS_ERROR ? "SENSOR ERROR" : "WARMING UP");
    gxText(cv, &gxFontLabel, (int)cx, r.y + r.h - 13, msg, m.scdSt == GX_SENS_ERROR ? GX_COL_BAD : GX_COL_WARN, 255, 1, 1);
  }
}

// -----------------------------------------------------------------------------
// History plot: the right edge is "now", each run of valid samples is drawn as
// one smooth curve and gaps stay empty. The marker sits on the newest sample.
// -----------------------------------------------------------------------------
static inline void gxPlotSeries(GxCanvas& cv, GxRect plot, const GxSeries& s, float lo, float hi, const GxPlotStyle& st) {
  const float dxs = (float)plot.w / (float)(GX_HIST - 1);
  int i = 0;
  while (i < s.n) {
    if (gxIsGap(s.v[i])) {
      i++;
      continue;
    }
    int j = i;
    while (j + 1 < s.n && !gxIsGap(s.v[j + 1])) j++;
    int slot = GX_HIST - s.n + j;  // 0 = left edge .. GX_HIST-1 = right edge
    bool newest = (j == s.n - 1);
    if (slot >= 1) {
      GxRect pr = plot;
      GxPlotStyle rs = st;
      if (!newest) {
        pr.w = (int16_t)(dxs * (float)slot + 0.5f);
        rs.colB = gxLerp(st.colA, st.colB, (float)pr.w / (float)plot.w);
        rs.marker = false;
      }
      if (pr.w > 0) gxPlot(cv, pr, s.v + i, j - i + 1, slot + 1, lo, hi, rs);
    }
    i = j + 1;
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
  float lo, hi;
  if (hs->range(lo, hi) >= 2) {
    float mid = 0.5f * (lo + hi), span = hi - lo;
    if (span < minSpan) span = minSpan;
    lo = mid - span * 0.6f;
    hi = mid + span * 0.6f;
    GxRect pr = {(int16_t)(r.x + 8), (int16_t)(r.y + 17), (int16_t)(r.w - 16), (int16_t)(r.h - 22)};
    GxPlotStyle st = {c1, c2, 1.2f, 30, 0, 105, false};
    gxPlotSeries(cv, pr, *hs, lo, hi, st);
  }

  gxText(cv, &gxFontLabel, r.x + 10, r.y + 14, label, GX_COL_MUTED, 255, 1);

  // value + second line (a shorter variant is used if the first does not fit)
  char vb[16], sb[40], sb2[40];
  const char* unit = "";
  sb[0] = sb2[0] = 0;
  bool arrow = false;
  if (!valid) {
    snprintf(vb, sizeof(vb), "--");
    bool absent, error;
    if (kind == GX_CARD_VOC) {
      absent = m.sgpSt == GX_SENS_ABSENT;
      error = m.sgpSt == GX_SENS_ERROR;
    } else {
      absent = m.shtSt == GX_SENS_ABSENT && m.scdSt == GX_SENS_ABSENT;
      error = !absent && m.shtSt != GX_SENS_INIT && m.scdSt != GX_SENS_INIT;
    }
    if (absent) snprintf(sb, sizeof(sb), "sensor not found");
    else if (error) snprintf(sb, sizeof(sb), "sensor error");
    else if (kind == GX_CARD_VOC && m.vocWarmupS > 0) snprintf(sb, sizeof(sb), "sensor warm-up %ds", m.vocWarmupS);
    else snprintf(sb, sizeof(sb), "waiting for data");
  } else if (kind == GX_CARD_TEMP) {
    snprintf(vb, sizeof(vb), "%.1f", (double)show);
    unit = GX_DEG "C";
    arrow = m.tTrendValid && fabsf(m.tTrend10) >= 0.1f;
    if (m.feelsValid) snprintf(sb, sizeof(sb), "feels %.1f" GX_DEG, (double)m.feelsC);
    else if (arrow) snprintf(sb, sizeof(sb), "%+.1f" GX_DEG " / 10 min", (double)m.tTrend10);
    else if (m.tTrendValid) snprintf(sb, sizeof(sb), "steady");
  } else if (kind == GX_CARD_RH) {
    snprintf(vb, sizeof(vb), "%.1f", (double)show);
    unit = "%";
    snprintf(sb, sizeof(sb), "dew point %.1f" GX_DEG, (double)m.dewC);
  } else {
    snprintf(vb, sizeof(vb), "%d", (int)(show + 0.5f));
    if (m.vocSettling) {
      snprintf(sb, sizeof(sb), "adapting...");
    } else if (m.sgp41 && m.noxValid) {
      int nox = (int)(m.nox + 0.5f);
      snprintf(sb, sizeof(sb), "%s  NOx %d", gxVocLabel(show), nox);
      snprintf(sb2, sizeof(sb2), "%s  NOx %d", show < 80.f ? "clean" : gxVocLabel(show), nox);
    } else {
      snprintf(sb, sizeof(sb), "%s", gxVocLabel(show));
    }
  }

  int xr = r.x + r.w - 10, yb = r.y + 31;
  int uw = unit[0] ? gxText(cv, &gxFontSmall, xr, yb, unit, GX_COL_MUTED, 255, 0, 2) : 0;
  int vx = xr - uw - (uw ? 2 : 0);
  vx -= gxText(cv, &gxFontValue, vx, yb, vb, valid ? GX_COL_TEXT : GX_COL_FAINT, 255, 0, 2);

  // second line with optional trend arrow (temperature)
  int sx = r.x + 10, sy = r.y + 32;
  if (arrow) {
    bool up = m.tTrend10 > 0.f;
    float ax = (float)sx + 3.5f, ay = (float)sy - 4.f;
    if (up) gxTriangle(cv, ax - 3.5f, ay + 2.5f, ax + 3.5f, ay + 2.5f, ax, ay - 3.5f, c1, 230);
    else gxTriangle(cv, ax - 3.5f, ay - 2.5f, ax + 3.5f, ay - 2.5f, ax, ay + 3.5f, GX_COL_RH, 230);
    sx += 10;
  }
  const char* line = sb;
  if (sb2[0] && sx + gxTextWidth(&gxFontSmall, sb) > vx - 6) line = sb2;
  if (line[0]) gxText(cv, &gxFontSmall, sx, sy, line, GX_COL_FAINT);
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
  char msg[48], rate[12];
  GxRGB mc = GX_COL_MUTED;
  gxFmtRate(rate, sizeof(rate), m.aiSlopePerMin);
  if (!m.co2Valid) {
    const char* why = m.scdSt == GX_SENS_ABSENT ? "CO2 sensor not found" : (m.scdSt == GX_SENS_ERROR ? "CO2 sensor error" : "sensor warming up");
    snprintf(msg, sizeof(msg), "%s", why);
    mc = m.scdSt == GX_SENS_INIT ? GX_COL_MUTED : GX_COL_WARN;
  } else {
    switch (m.aiState) {
      case GX_AI_RISING:
        if (m.aiEtaMin >= 0) snprintf(msg, sizeof(msg), "1000 ppm in ~%d min", m.aiEtaMin);
        else snprintf(msg, sizeof(msg), "rising %s/min", rate);
        mc = GX_COL_WARN;
        break;
      case GX_AI_FALLING: snprintf(msg, sizeof(msg), "improving %s/min", rate); mc = GX_COL_OK; break;
      case GX_AI_VENTILATE: snprintf(msg, sizeof(msg), "open a window now"); mc = GX_COL_BAD; break;
      case GX_AI_STABLE: snprintf(msg, sizeof(msg), "stable"); mc = GX_COL_OK; break;
      default: snprintf(msg, sizeof(msg), "learning trend..."); break;
    }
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
  float a, b;
  bool haveCo2 = m.hCO2.range(a, b) > 0;
  if (haveCo2) {
    if (a - 40.f < lo) lo = floorf((a - 40.f) / 100.f) * 100.f;
    if (b + 60.f > hi) hi = ceilf((b + 60.f) / 100.f) * 100.f;
    if (hi >= 10000.f) {  // 0 / 6k / 12k: labels stay short
      lo = 0.f;
      hi = ceilf(hi / 2000.f) * 2000.f;
    }
  }
  // grid + labels
  for (int i = 0; i <= 2; i++) {
    float v = lo + (hi - lo) * (float)i / 2.f;
    int y = pl.y + pl.h - (int)((float)pl.h * (float)i / 2.f + 0.5f);
    gxHLine(cv, pl.x, pl.x + pl.w + 46, y, GX_RGB(140, 150, 220), 26, 2, 3);
    char t[16];
    if (hi >= 10000.f && i > 0) snprintf(t, sizeof(t), "%dk", (int)(v * 0.001f + 0.5f));
    else snprintf(t, sizeof(t), "%d", (int)(v + 0.5f));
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
  const float dxs = (float)pl.w / (float)(GX_HIST - 1);  // px per slot
  if (m.aiFitValid && m.hCO2.lastValid()) {
    // last measured value + trend, with the 95 % prediction interval of the fit
    const GxFit& f = m.aiFit;
    const float ky = (float)pl.h / (hi - lo);
    const float yBase = (float)(pl.y + pl.h);
    const float last = m.hCO2.v[m.hCO2.n - 1];
    const float yTop = (float)(pl.y - 2), yBot = (float)(pl.y + pl.h + 2);
    const GxRGB cc = gxCo2Color(last);
    for (int x = fx0; x < fx1; x++) {
      if (x < cv.x0 || x >= cv.x0 + cv.w) continue;
      float k = ((float)x + 0.5f - (float)fx0) / dxs;  // slots ahead
      float u = f.xLast + k;
      float mean = last + f.slope * k;
      float half = 1.96f * f.sigma * sqrtf(1.f + 1.f / (float)f.n + (u - f.meanX) * (u - f.meanX) / f.sxx);
      float y0 = gxClampf(yBase - (mean + half - lo) * ky, yTop, yBot);
      float y1 = gxClampf(yBase - (mean - half - lo) * ky, yTop, yBot);
      float yc = yBase - (mean - lo) * ky;
      float fade = 1.f - ((float)x + 0.5f - (float)fx0) / (float)(fx1 - fx0) * 0.6f;
      for (int y = (int)floorf(y0); y < (int)ceilf(y1); y++) {
        float cov = gxClampf(fminf((float)y + 1.f - y0, y1 - (float)y), 0.f, 1.f);
        gxBlend(cv, x, y, cc, (int)(42.f * cov * fade));
      }
      if (((x - fx0) / 3) % 2 == 0 && yc > yTop && yc < yBot) {
        for (int y = (int)floorf(yc - 1.5f); y <= (int)ceilf(yc + 1.5f); y++) {
          float d = fabsf((float)y + 0.5f - yc) - 0.6f;
          gxBlend(cv, x, y, cc, gxCovA(0.5f - d, (int)(220.f * fade)));
        }
      }
    }
  }
  if (haveCo2) {
    GxRGB cNow = GX_RGB(64, 196, 255);
    for (int i = m.hCO2.n - 1; i >= 0; i--) {
      if (gxIsGap(m.hCO2.v[i])) continue;
      cNow = gxCo2Color(m.hCO2.v[i]);
      break;
    }
    GxPlotStyle st = {GX_RGB(64, 196, 255), cNow, 2.0f, 70, 46, 255, true};
    gxPlotSeries(cv, pl, m.hCO2, lo, hi, st);
  } else {
    gxText(cv, &gxFontSmall, pl.x + pl.w / 2, pl.y + pl.h / 2 + 4, m.co2Valid ? "collecting data..." : "no CO2 data yet", GX_COL_FAINT, 255, 0, 1);
  }
  gxText(cv, &gxFontSmall, pl.x, pl.y + pl.h + 12, "-15 min", GX_COL_FAINT);
  gxText(cv, &gxFontSmall, pl.x + pl.w, pl.y + pl.h + 12, "now", GX_COL_FAINT, 255, 0, 2);

  // ---- temperature + humidity ----
  GxRect p2 = {(int16_t)(r.x + 34), (int16_t)(r.y + 102), (int16_t)(r.w - 34 - 52), 28};
  gxText(cv, &gxFontLabel, r.x + 12, p2.y + 12, "T", GX_COL_TEMP, 255, 1);
  gxText(cv, &gxFontLabel, r.x + 12, p2.y + 26, "RH", GX_COL_RH, 255, 1);
  if (m.hT.range(a, b) >= 2) {
    float mid = 0.5f * (a + b), sp = fmaxf(b - a, 1.f);
    GxPlotStyle st = {GX_COL_TEMP, GX_COL_TEMP2, 1.6f, 0, 34, 255, true};
    gxPlotSeries(cv, p2, m.hT, mid - sp * 0.65f, mid + sp * 0.65f, st);
  }
  if (m.hRH.range(a, b) >= 2) {
    float mid = 0.5f * (a + b), sp = fmaxf(b - a, 4.f);
    GxPlotStyle st = {GX_COL_RH, GX_COL_RH2, 1.6f, 0, 34, 255, true};
    gxPlotSeries(cv, p2, m.hRH, mid - sp * 0.65f, mid + sp * 0.65f, st);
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
    else if (rows[i].st == GX_SENS_INIT || (i == 2 && m.vocWarmupS > 0)) what = "starting up";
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
  gxText(cv, &gxFontLabel, x0, y, "SYSTEM", GX_COL_MUTED, 255, 1);
  if (m.bgMode != 2) {  // no PSRAM: everything works, but slower and with less free RAM
    gxText(cv, &gxFontSmall, xv, y, "PSRAM off - set PSRAM: OPI PSRAM", GX_COL_WARN);
  } else {
    char up[16];
    gxFmtTime(up, sizeof(up), m.uptimeS);
    snprintf(b, sizeof(b), "up %s  RAM %uK  PSRAM %.1fM", up, (unsigned)m.heapKB, (double)m.psramKB / 1024.0);
    if (gxTextWidth(&gxFontSmall, b) > r.x + r.w - 10 - xv)
      snprintf(b, sizeof(b), "RAM %uK  PSRAM %.1fM", (unsigned)m.heapKB, (double)m.psramKB / 1024.0);
    gxText(cv, &gxFontSmall, xv, y, b, GX_COL_TEXT);
  }
  y += 19;
  if (m.cloudSt == GX_CLOUD_OFF) {
    gxText(cv, &gxFontLabel, x0, y, "BUTTONS", GX_COL_MUTED, 255, 1);
    gxText(cv, &gxFontSmall, xv, y, "IO14 next page    IO0 previous", GX_COL_FAINT);
  } else {
    gxText(cv, &gxFontLabel, x0, y, "CLOUD", GX_COL_MUTED, 255, 1);
    GxRGB cc = GX_COL_WARN;
    switch (m.cloudSt) {
      case GX_CLOUD_ONLINE: snprintf(b, sizeof(b), "online   id %s", m.cloudId); cc = GX_COL_OK; break;
      case GX_CLOUD_WIFI: snprintf(b, sizeof(b), "Wi-Fi ok, contacting server..."); break;
      case GX_CLOUD_CONNECTING: snprintf(b, sizeof(b), "joining Wi-Fi..."); break;
      default: snprintf(b, sizeof(b), "no connection - retrying"); cc = GX_COL_BAD; break;
    }
    gxText(cv, &gxFontSmall, xv, y, b, cc);
  }
}

// -----------------------------------------------------------------------------
// Boot splash
// -----------------------------------------------------------------------------
static inline void gxDrawSplash(GxCanvas& cv, const char* line, float progress, const char* warn = NULL) {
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
  if (warn) gxText(cv, &gxFontSmall, (int)cx, 18, warn, GX_COL_WARN, 255, 0, 1);
}

// -----------------------------------------------------------------------------
// Whole page in one pass (page switch): every pixel is composed and pushed once
// -----------------------------------------------------------------------------
static inline bool gxHits(const GxCanvas& cv, GxRect r) {
  return r.x < cv.x0 + cv.w && r.x + r.w > cv.x0 && r.y < cv.y0 + cv.h && r.y + r.h > cv.y0;
}

static inline void gxDrawPage(GxCanvas& cv, const GxModel& m) {
  if (gxHits(cv, kGxHeader)) gxDrawHeader(cv, m, kGxHeader);
  if (m.page == 0) {
    if (gxHits(cv, kGxCo2Card)) gxDrawCo2Card(cv, m, kGxCo2Card);
    if (gxHits(cv, kGxCardT)) gxDrawMetricCard(cv, m, kGxCardT, GX_CARD_TEMP);
    if (gxHits(cv, kGxCardRH)) gxDrawMetricCard(cv, m, kGxCardRH, GX_CARD_RH);
    if (gxHits(cv, kGxCardVOC)) gxDrawMetricCard(cv, m, kGxCardVOC, GX_CARD_VOC);
  } else if (gxHits(cv, kGxBigCard)) {
    if (m.page == 1) gxDrawTrends(cv, m, kGxBigCard);
    else gxDrawSystem(cv, m, kGxBigCard);
  }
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
