//
// GUIslice Library Examples
// - Example 60 (Arduino): "ATMOS" galaxy air-quality dashboard
//   - LILYGO T-Display-S3 (ESP32-S3, ST7789 1.9" 170x320, 8-bit parallel)
//   - Sensirion SHT45 (temperature / humidity), SCD41 (CO2) and
//     SGP40 / SGP41 (VOC / NOx index), daisy-chained on the Qwiic
//     (JST-SH 1.0 mm) connector
//   - GUIslice pages + custom draw callbacks rendered by an anti-aliased
//     software renderer (gx_*.h): deep-space background, frosted glass
//     cards, ring gauge, smooth monotone-cubic graphs, trend forecast
//   - No touch: the two buttons (IO0 / IO14) change the page
//
// ARDUINO IDE SETTINGS (Tools menu)
//   Board            : ESP32S3 Dev Module
//   USB CDC On Boot  : Enabled   (GPIO43/44 are the I2C connector, not UART0)
//   Flash Size       : 16MB (128Mb)
//   Partition Scheme : 16M Flash (3MB APP/9.9MB FATFS)
//   PSRAM            : OPI PSRAM
//   USB Mode         : Hardware CDC and JTAG
//
// LIBRARIES
//   - GUIslice   : src/GUIslice_config.h -> enable
//                  #include "../configs/esp-tftespi-tdisplay_s3-notouch.h"
//   - TFT_eSPI   : User_Setup_Select.h -> enable
//                  #include <User_Setups/Setup206_LilyGo_T_Display_S3.h>
//   - Sensirion Gas Index Algorithm (Library Manager)
//
// See README.md in this folder (Thai) for the full guide.
//
// ARDUINO NOTES:
// - GUIslice_config.h must be edited to match the pinout connections
//   between the Arduino CPU and the display controller (see ADAGFX_PIN_*).
//

#include "GUIslice.h"
#include "GUIslice_drv.h"

#if !defined(DRV_DISP_TFT_ESPI)
#error "ex60 needs the TFT_eSPI driver: enable configs/esp-tftespi-tdisplay_s3-notouch.h in GUIslice_config.h"
#endif
#if !(GSLC_ROTATE == 1 || GSLC_ROTATE == 3)
#error "ex60 is a landscape layout: set GSLC_ROTATE to 1 (or 3) in the GUIslice config"
#endif

#include <TFT_eSPI.h>
#if !(defined(TFT_WIDTH) && defined(TFT_HEIGHT) && TFT_WIDTH == 170 && TFT_HEIGHT == 320)
#error "TFT_eSPI is not set up for the T-Display-S3: enable Setup206_LilyGo_T_Display_S3.h in TFT_eSPI/User_Setup_Select.h"
#endif

#include "sensors.h"
#include "gx_ui.h"

#if defined(ESP32)
#include <esp_heap_caps.h>
#endif

// ------------------------------------------------
// Board pins (LILYGO T-Display-S3)
// ------------------------------------------------
#define PIN_POWER_ON 15  // LCD power rail; must be HIGH when running from battery
#define PIN_BTN_PREV 0   // BOOT button, active LOW (10K pull-up on the board)
#define PIN_BTN_NEXT 14  // KEY button, active LOW (100K pull-up + 100 nF on the board)

// Serial log only when USB CDC is the Serial port; otherwise Serial would be
// UART0 on GPIO43/44, which are the pins of the I2C (Qwiic) connector.
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
#define ATMOS_LOG 1
#else
#define ATMOS_LOG 0
#endif

// ------------------------------------------------
// GUIslice resources
// ------------------------------------------------
enum { E_PG_BOOT = 0, E_PG_MAIN, E_PG_TRENDS, E_PG_SYSTEM };
enum {
  E_EL_SPLASH = 0,
  E_EL_BG_MAIN,
  E_EL_HDR_MAIN,
  E_EL_CO2,
  E_EL_TEMP,
  E_EL_RH,
  E_EL_VOC,
  E_EL_BG_TRENDS,
  E_EL_HDR_TRENDS,
  E_EL_TRENDS,
  E_EL_BG_SYSTEM,
  E_EL_HDR_SYSTEM,
  E_EL_SYSTEM,
  E_EL_COUNT
};
enum { E_FONT_TXT = 0, MAX_FONT };

#define MAX_PAGE 4
#define MAX_ELEM_BOOT 1
#define MAX_ELEM_MAIN 6
#define MAX_ELEM_TRENDS 3
#define MAX_ELEM_SYSTEM 3

static gslc_tsGui m_gui;
static gslc_tsDriver m_drv;
static gslc_tsFont m_asFont[MAX_FONT];
static gslc_tsPage m_asPage[MAX_PAGE];
static gslc_tsElem m_asBootElem[MAX_ELEM_BOOT];
static gslc_tsElemRef m_asBootElemRef[MAX_ELEM_BOOT];
static gslc_tsElem m_asMainElem[MAX_ELEM_MAIN];
static gslc_tsElemRef m_asMainElemRef[MAX_ELEM_MAIN];
static gslc_tsElem m_asTrendsElem[MAX_ELEM_TRENDS];
static gslc_tsElemRef m_asTrendsElemRef[MAX_ELEM_TRENDS];
static gslc_tsElem m_asSystemElem[MAX_ELEM_SYSTEM];
static gslc_tsElemRef m_asSystemElemRef[MAX_ELEM_SYSTEM];

static gslc_tsElemRef* g_ref[E_EL_COUNT];

// ------------------------------------------------
// Application state
// ------------------------------------------------
static TFT_eSPI* g_tft = NULL;
static AirSensors S;
static GxModel g_m;
static const char* g_splashMsg = "";
static float g_splashProg = 0.f;

static uint32_t g_lastTick = 0, g_lastHist = 0, g_lastLog = 0;
static uint32_t g_histVersion = 0;
static uint32_t g_sig[E_EL_COUNT];

// Buttons (active LOW). Declared before any function: the Arduino IDE adds
// function prototypes above the first function of the sketch.
struct Button {
  uint8_t pin;
  bool raw, stable;
  uint32_t changedAt;
};
static Button g_btnPrev = {PIN_BTN_PREV, false, false, 0};
static Button g_btnNext = {PIN_BTN_NEXT, false, false, 0};

#if ATMOS_LOG
static int16_t DebugOut(char ch) {
  if (ch == (char)'\n') Serial.println("");
  else Serial.write(ch);
  return 0;
}
#endif

// ------------------------------------------------
// Renderer glue
// ------------------------------------------------
static void pushToTft(int x, int y, int w, int h, const uint16_t* px) {
  g_tft->setSwapBytes(true);  // buffer holds native RGB565 values
  g_tft->pushImage(x, y, w, h, (uint16_t*)px);
}

static void* allocPsram(size_t n) {
#if defined(ESP32)
  return heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);  // NULL without PSRAM
#else
  return malloc(n);
#endif
}

static void* allocFast(size_t n) {
#if defined(ESP32)
  return heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
#else
  return malloc(n);
#endif
}

static void rdNone(GxCanvas& cv, const void* c, GxRect r) {
  (void)cv;
  (void)c;
  (void)r;
}
static void rdSplash(GxCanvas& cv, const void* c, GxRect r) {
  (void)c;
  (void)r;
  gxDrawSplash(cv, g_splashMsg, g_splashProg);
}
static void rdHeader(GxCanvas& cv, const void* c, GxRect r) { gxDrawHeader(cv, *(const GxModel*)c, r); }
static void rdCo2(GxCanvas& cv, const void* c, GxRect r) { gxDrawCo2Card(cv, *(const GxModel*)c, r); }
static void rdTemp(GxCanvas& cv, const void* c, GxRect r) { gxDrawMetricCard(cv, *(const GxModel*)c, r, GX_CARD_TEMP); }
static void rdRh(GxCanvas& cv, const void* c, GxRect r) { gxDrawMetricCard(cv, *(const GxModel*)c, r, GX_CARD_RH); }
static void rdVoc(GxCanvas& cv, const void* c, GxRect r) { gxDrawMetricCard(cv, *(const GxModel*)c, r, GX_CARD_VOC); }
static void rdTrends(GxCanvas& cv, const void* c, GxRect r) { gxDrawTrends(cv, *(const GxModel*)c, r); }
static void rdSystem(GxCanvas& cv, const void* c, GxRect r) { gxDrawSystem(cv, *(const GxModel*)c, r); }

// One draw callback for every element: dispatch on the element ID
static bool CbDraw(void* pvGui, void* pvElemRef, gslc_teRedrawType eRedraw) {
  (void)eRedraw;
  gslc_tsGui* pGui = (gslc_tsGui*)(pvGui);
  gslc_tsElemRef* pElemRef = (gslc_tsElemRef*)(pvElemRef);
  gslc_tsElem* pElem = gslc_GetElemFromRef(pGui, pElemRef);
  if (pElem) {
    GxRect r = {pElem->rElem.x, pElem->rElem.y, (int16_t)pElem->rElem.w, (int16_t)pElem->rElem.h};
    GxDrawFn fn = rdNone;
    switch (pElem->nId) {
      case E_EL_SPLASH: fn = rdSplash; break;
      case E_EL_HDR_MAIN:
      case E_EL_HDR_TRENDS:
      case E_EL_HDR_SYSTEM: fn = rdHeader; break;
      case E_EL_CO2: fn = rdCo2; break;
      case E_EL_TEMP: fn = rdTemp; break;
      case E_EL_RH: fn = rdRh; break;
      case E_EL_VOC: fn = rdVoc; break;
      case E_EL_TRENDS: fn = rdTrends; break;
      case E_EL_SYSTEM: fn = rdSystem; break;
      default: fn = rdNone; break;  // backgrounds: deep space only
    }
    gxRender(r, fn, &g_m);
  }
  gslc_ElemSetRedraw(pGui, pElemRef, GSLC_REDRAW_NONE);
  return true;
}

static gslc_tsElemRef* addPanel(int16_t id, int16_t page, GxRect r) {
  gslc_tsElemRef* ref = gslc_ElemCreateBox(&m_gui, id, page, (gslc_tsRect){r.x, r.y, (uint16_t)r.w, (uint16_t)r.h});
  if (ref) gslc_ElemSetDrawFunc(&m_gui, ref, &CbDraw);
  g_ref[id] = ref;
  return ref;
}

static bool InitGUIslice() {
  if (!gslc_Init(&m_gui, &m_drv, m_asPage, MAX_PAGE, m_asFont, MAX_FONT)) return false;
  if (!gslc_FontSet(&m_gui, E_FONT_TXT, GSLC_FONTREF_PTR, NULL, 1)) return false;

  gslc_PageAdd(&m_gui, E_PG_BOOT, m_asBootElem, MAX_ELEM_BOOT, m_asBootElemRef, MAX_ELEM_BOOT);
  gslc_PageAdd(&m_gui, E_PG_MAIN, m_asMainElem, MAX_ELEM_MAIN, m_asMainElemRef, MAX_ELEM_MAIN);
  gslc_PageAdd(&m_gui, E_PG_TRENDS, m_asTrendsElem, MAX_ELEM_TRENDS, m_asTrendsElemRef, MAX_ELEM_TRENDS);
  gslc_PageAdd(&m_gui, E_PG_SYSTEM, m_asSystemElem, MAX_ELEM_SYSTEM, m_asSystemElemRef, MAX_ELEM_SYSTEM);
  // Page background as close as possible to the space colour (seen only for
  // a moment while a page is being drawn)
  gslc_SetBkgndColor(&m_gui, (gslc_tsColor){6, 7, 20});

  addPanel(E_EL_SPLASH, E_PG_BOOT, kGxFull);

  addPanel(E_EL_BG_MAIN, E_PG_MAIN, kGxFull);
  addPanel(E_EL_HDR_MAIN, E_PG_MAIN, kGxHeader);
  addPanel(E_EL_CO2, E_PG_MAIN, kGxCo2Card);
  addPanel(E_EL_TEMP, E_PG_MAIN, kGxCardT);
  addPanel(E_EL_RH, E_PG_MAIN, kGxCardRH);
  addPanel(E_EL_VOC, E_PG_MAIN, kGxCardVOC);

  addPanel(E_EL_BG_TRENDS, E_PG_TRENDS, kGxFull);
  addPanel(E_EL_HDR_TRENDS, E_PG_TRENDS, kGxHeader);
  addPanel(E_EL_TRENDS, E_PG_TRENDS, kGxBigCard);

  addPanel(E_EL_BG_SYSTEM, E_PG_SYSTEM, kGxFull);
  addPanel(E_EL_HDR_SYSTEM, E_PG_SYSTEM, kGxHeader);
  addPanel(E_EL_SYSTEM, E_PG_SYSTEM, kGxBigCard);
  return true;
}

// ------------------------------------------------
// Boot splash (progress callback for the sensor start-up)
// ------------------------------------------------
static void Splash(const char* msg, float progress) {
  g_splashMsg = msg;
  g_splashProg = progress;
  gslc_ElemSetRedraw(&m_gui, g_ref[E_EL_SPLASH], GSLC_REDRAW_INC);
  gslc_Update(&m_gui);
#if ATMOS_LOG
  if (Serial) Serial.printf("[ATMOS] %s\n", msg);
#endif
}

// ------------------------------------------------
// Model update
// ------------------------------------------------
static void Ease(float& shown, float target, float k, float snap) {
  float d = target - shown;
  if (fabsf(d) <= snap) shown = target;
  else shown += d * k;
}

static void UpdateModel(uint32_t now) {
  float dt = (float)(now - g_lastTick) * 0.001f;
  if (dt > 0.5f) dt = 0.5f;
  g_lastTick = now;

  g_m.shtSt = S.shtSt;
  g_m.scdSt = S.scdSt;
  g_m.sgpSt = S.sgpSt;
  g_m.sgp41 = S.sgp41;
  g_m.sda = S.sda;
  g_m.scl = S.scl;
  g_m.foundN = S.foundN;
  memcpy(g_m.foundAddr, S.found, S.foundN < sizeof(g_m.foundAddr) ? S.foundN : sizeof(g_m.foundAddr));
  if (g_m.foundN > sizeof(g_m.foundAddr)) g_m.foundN = sizeof(g_m.foundAddr);

  // Temperature / humidity: SHT45 (+-0.1 C) first, SCD41 as a fallback
  bool th = S.shtValid && S.shtSt != SNS_ERROR;
  float t = S.shtT, rh = S.shtRH;
  g_m.thFromScd = false;
  if (!th && S.scdValid) {
    th = true;
    t = S.scdT;
    rh = S.scdRH;
    g_m.thFromScd = true;
  }
  bool wasT = g_m.tValid;
  g_m.tValid = g_m.rhValid = th;
  if (th) {
    g_m.tC = t;
    g_m.rh = rh;
    g_m.dewC = gxDewPoint(t, rh);
    g_m.feelsC = gxHeatIndex(t, rh);
    if (t < g_m.tMin) g_m.tMin = t;
    if (t > g_m.tMax) g_m.tMax = t;
    if (rh < g_m.rhMin) g_m.rhMin = rh;
    if (rh > g_m.rhMax) g_m.rhMax = rh;
  }
  bool wasCo2 = g_m.co2Valid;
  g_m.co2Valid = S.scdValid;
  if (S.scdValid) g_m.co2 = S.co2;
  bool wasVoc = g_m.vocValid;
  g_m.vocValid = S.vocValid;
  g_m.noxValid = S.noxValid;
  if (S.vocValid) g_m.voc = (float)S.vocIdx;
  if (S.noxValid) g_m.nox = (float)S.noxIdx;
  g_m.vocWarmupS = snsVocWarmupLeft(S);
  g_m.vocSettling = S.vocValid && S.vocSamples < 120;

  // eased display values (first valid sample snaps)
  float k = 1.f - expf(-dt / 0.22f);
  if (g_m.tValid) {
    if (!wasT) {
      g_m.tShow = g_m.tC;
      g_m.rhShow = g_m.rh;
    }
    Ease(g_m.tShow, g_m.tC, k, 0.004f);
    Ease(g_m.rhShow, g_m.rh, k, 0.004f);
  }
  if (g_m.co2Valid) {
    if (!wasCo2) g_m.co2Show = g_m.co2;
    Ease(g_m.co2Show, g_m.co2, k, 0.4f);
  }
  if (g_m.vocValid) {
    if (!wasVoc) g_m.vocShow = g_m.voc;
    Ease(g_m.vocShow, g_m.voc, k, 0.4f);
  }

  // 5 s history + trend model
  if (now - g_lastHist >= (uint32_t)GX_HIST_PERIOD_S * 1000U) {
    g_lastHist = now;
    if (g_m.tValid) {
      g_m.hT.push(g_m.tC);
      g_m.hRH.push(g_m.rh);
    }
    if (g_m.co2Valid) g_m.hCO2.push(g_m.co2);
    if (g_m.vocValid) g_m.hVOC.push(g_m.voc);
    gxModelUpdateTrends(g_m);
    g_histVersion++;
  }

  g_m.uptimeS = now / 1000U;
  g_m.pulse = (float)(now % 2000U) / 2000.f;
#if defined(ESP32)
  g_m.heapKB = ESP.getFreeHeap() / 1024U;
  g_m.psramKB = ESP.getFreePsram() / 1024U;
#endif
}

// ------------------------------------------------
// Redraw only what changed (signature per element)
// ------------------------------------------------
static inline uint32_t Mix(uint32_t h, int32_t v) { return (h ^ (uint32_t)v) * 16777619U; }
static inline int32_t Q(float v, float scale) { return (int32_t)lroundf(v * scale); }

static uint32_t Signature(int id) {
  uint32_t h = 2166136261U;
  const GxModel& m = g_m;
  switch (id) {
    case E_EL_HDR_MAIN:
    case E_EL_HDR_TRENDS:
    case E_EL_HDR_SYSTEM:
      h = Mix(h, m.page);
      h = Mix(h, (int32_t)m.uptimeS);
      h = Mix(h, (int32_t)(m.pulse * 20.f));
      h = Mix(h, m.shtSt * 16 + m.scdSt * 4 + m.sgpSt);
      return h;
    case E_EL_CO2:
      h = Mix(h, m.co2Valid);
      h = Mix(h, m.scdSt);
      h = Mix(h, Q(m.co2Show, 1.f));
      h = Mix(h, m.aiFitValid);
      h = Mix(h, m.aiFitValid ? Q(m.aiSlopePerMin, 1.f) : 0);
      return h;
    case E_EL_TEMP:
      h = Mix(h, m.tValid);
      h = Mix(h, Q(m.tShow, 10.f));
      h = Mix(h, Q(m.feelsC, 10.f));
      h = Mix(h, m.tTrendValid ? Q(m.tTrend10, 10.f) : 0);
      h = Mix(h, (int32_t)g_histVersion);
      h = Mix(h, m.shtSt * 4 + m.scdSt);
      return h;
    case E_EL_RH:
      h = Mix(h, m.rhValid);
      h = Mix(h, Q(m.rhShow, 10.f));
      h = Mix(h, Q(m.dewC, 10.f));
      h = Mix(h, (int32_t)g_histVersion);
      h = Mix(h, m.shtSt * 4 + m.scdSt);
      return h;
    case E_EL_VOC:
      h = Mix(h, m.vocValid);
      h = Mix(h, Q(m.vocShow, 1.f));
      h = Mix(h, m.noxValid ? Q(m.nox, 1.f) : -1);
      h = Mix(h, m.vocWarmupS);
      h = Mix(h, m.vocSettling);
      h = Mix(h, m.sgpSt);
      h = Mix(h, (int32_t)g_histVersion);
      return h;
    case E_EL_TRENDS:
      h = Mix(h, (int32_t)g_histVersion);
      h = Mix(h, m.aiState);
      h = Mix(h, m.aiEtaMin);
      h = Mix(h, Q(m.tShow, 10.f));
      h = Mix(h, Q(m.rhShow, 1.f));
      h = Mix(h, m.tValid);
      return h;
    case E_EL_SYSTEM:
      h = Mix(h, (int32_t)m.uptimeS);
      h = Mix(h, m.shtSt * 16 + m.scdSt * 4 + m.sgpSt);
      h = Mix(h, m.sgp41);
      h = Mix(h, m.foundN);
      h = Mix(h, m.sda * 64 + m.scl);
      h = Mix(h, m.vocWarmupS > 0);
      h = Mix(h, m.thFromScd);
      return h;
    default: return 0;
  }
}

// flag = false: only remember the signatures (the page is about to be fully redrawn)
static void FlagChanged(bool flag) {
  static const int8_t kMain[] = {E_EL_HDR_MAIN, E_EL_CO2, E_EL_TEMP, E_EL_RH, E_EL_VOC};
  static const int8_t kTrends[] = {E_EL_HDR_TRENDS, E_EL_TRENDS};
  static const int8_t kSystem[] = {E_EL_HDR_SYSTEM, E_EL_SYSTEM};
  const int8_t* ids;
  int n;
  switch (g_m.page) {
    case 1: ids = kTrends; n = sizeof(kTrends); break;
    case 2: ids = kSystem; n = sizeof(kSystem); break;
    default: ids = kMain; n = sizeof(kMain); break;
  }
  for (int i = 0; i < n; i++) {
    int id = ids[i];
    uint32_t sig = Signature(id);
    if (sig != g_sig[id]) {
      g_sig[id] = sig;
      if (flag) gslc_ElemSetRedraw(&m_gui, g_ref[id], GSLC_REDRAW_INC);
    }
  }
}

static void GotoPage(int idx) {
  static const int16_t kPages[3] = {E_PG_MAIN, E_PG_TRENDS, E_PG_SYSTEM};
  g_m.page = (uint8_t)idx;
  FlagChanged(false);
  gslc_SetPageCur(&m_gui, kPages[idx]);  // GUIslice redraws the whole page
}

// ------------------------------------------------
// Buttons (debounced, act on press)
// ------------------------------------------------
static bool Pressed(Button& b, uint32_t now) {
  bool r = digitalRead(b.pin) == LOW;
  if (r != b.raw) {
    b.raw = r;
    b.changedAt = now;
  }
  if (r != b.stable && now - b.changedAt >= 25) {
    b.stable = r;
    return r;
  }
  return false;
}

// ------------------------------------------------
// Serial log (CSV, every 5 s)
// ------------------------------------------------
static void LogTick(uint32_t now) {
#if ATMOS_LOG
  if (now - g_lastLog < 5000) return;
  g_lastLog = now;
  if (!Serial || Serial.availableForWrite() < 96) return;  // never block without a USB host
  Serial.printf("t=%.2f rh=%.2f co2=%.0f voc=%ld nox=%ld | sht=%u scd=%u sgp=%u%s err=%lu/%lu/%lu\n",
                (double)S.shtT, (double)S.shtRH, (double)S.co2, (long)S.vocIdx, (long)S.noxIdx, S.shtSt, S.scdSt,
                S.sgpSt, S.sgp41 ? "(41)" : "(40)", (unsigned long)S.shtErr, (unsigned long)S.scdErr,
                (unsigned long)S.sgpErr);
#else
  (void)now;
#endif
}

// ------------------------------------------------
// Arduino
// ------------------------------------------------
void setup() {
  pinMode(PIN_POWER_ON, OUTPUT);
  digitalWrite(PIN_POWER_ON, HIGH);
  pinMode(PIN_BTN_PREV, INPUT_PULLUP);
  pinMode(PIN_BTN_NEXT, INPUT_PULLUP);

#if ATMOS_LOG
  Serial.begin(115200);
  gslc_InitDebug(&DebugOut);
#endif

  gxModelInit(g_m);
  if (!InitGUIslice()) return;
  g_tft = (TFT_eSPI*)gslc_GetDriverDisp(&m_gui);
  g_tft->fillScreen(TFT_BLACK);  // hide random panel RAM while the background is built

  gxSetPushFn(pushToTft);
  gxSetAllocFn(allocPsram, allocFast);
  gxRendererInit();
  gxBuildSpaceCache();  // ~0.4 MB in PSRAM; without PSRAM it is computed per pixel

  gslc_SetPageCur(&m_gui, E_PG_BOOT);
  Splash("starting sensors...", 0.08f);
  while (millis() < 1200) delay(10);  // SCD41 needs up to 1 s after power-up

  snsBegin(S, Splash);
#if ATMOS_LOG
  if (Serial) {
    Serial.printf("[ATMOS] I2C SDA=%d SCL=%d, found:", S.sda, S.scl);
    for (int i = 0; i < S.foundN; i++) Serial.printf(" 0x%02X", S.found[i]);
    Serial.printf("\n[ATMOS] SHT45=%u SCD41=%u SGP4x=%u (%s, feature 0x%04X)\n", S.shtSt, S.scdSt, S.sgpSt,
                  S.sgp41 ? "SGP41" : "SGP40", S.sgpFeature);
  }
#endif
  delay(300);
  g_lastTick = g_lastHist = millis();
  UpdateModel(millis());
  GotoPage(0);
}

void loop() {
  uint32_t now = millis();
  snsPoll(S, now);

  if (Pressed(g_btnNext, now)) GotoPage((g_m.page + 1) % 3);
  if (Pressed(g_btnPrev, now)) GotoPage((g_m.page + 2) % 3);

  if (now - g_lastTick >= 33) {  // ~30 fps animation tick
    UpdateModel(now);
    FlagChanged(true);
  }
  gslc_Update(&m_gui);
  LogTick(now);
}
