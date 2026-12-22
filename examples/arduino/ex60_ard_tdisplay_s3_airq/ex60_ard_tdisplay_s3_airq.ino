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

#if !defined(ESP32)
#error "ex60 is written for the ESP32-S3 (LILYGO T-Display-S3)"
#endif
#if !defined(BOARD_HAS_PSRAM)
#warning "PSRAM is disabled: set Tools > PSRAM to 'OPI PSRAM' (the display redraws slower without it)"
#endif

#include <esp_heap_caps.h>
#include <esp_timer.h>

#define ATMOS_FW_VERSION "1.2.0"
#include "sensors.h"
#include "gx_ui.h"

// Optional Wi-Fi uplink to a web dashboard. It is compiled in only when
// atmos_cloud.h is in the sketch folder (it is not part of this example), and
// even then the radio stays off until it is configured over USB.
#if defined(__has_include)
#if __has_include("atmos_cloud.h")
#include "atmos_cloud.h"
#endif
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
enum { E_PG_BOOT = 0, E_PG_MAIN, E_PG_TRENDS, E_PG_BOARDS, E_PG_SYSTEM };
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
  E_EL_BG_BOARDS,
  E_EL_HDR_BOARDS,
  E_EL_BOARDS,
  E_EL_BG_SYSTEM,
  E_EL_HDR_SYSTEM,
  E_EL_SYSTEM,
  E_EL_COUNT
};
enum { E_FONT_TXT = 0, MAX_FONT };

#define MAX_PAGE 5
#define MAX_ELEM_BOOT 1
#define MAX_ELEM_MAIN 6
#define MAX_ELEM_TRENDS 3
#define MAX_ELEM_BOARDS 3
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
static gslc_tsElem m_asBoardsElem[MAX_ELEM_BOARDS];
static gslc_tsElemRef m_asBoardsElemRef[MAX_ELEM_BOARDS];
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

static bool g_ready = false;  // GUI initialised
static uint32_t g_lastTick = 0, g_lastHist = 0, g_lastLog = 0;
static GxAverager g_avg;              // the numbers on the screen are means of GX_AVG_N readings
static uint32_t g_histTicks = 0;
static uint32_t g_lastShow = 0;       // last time all averages were renewed together
static uint32_t g_flashAt = 0;        // start of the blink, valid while g_m.flashMask != 0
static uint32_t g_showVersion = 0;    // changes when anything on the cards does
#define FLASH_MS 900
static uint32_t g_sig[E_EL_COUNT];
static uint32_t g_drawnAt[E_EL_COUNT];

// Buttons (active LOW), latched by an interrupt so that a short tap is never
// lost while the screen is being redrawn. Declared before any function: the
// Arduino IDE adds function prototypes above the first function of the sketch.
struct Button {
  uint8_t pin;
  volatile uint32_t lastEdge;
  volatile uint8_t presses;
};
static Button g_btnPrev = {PIN_BTN_PREV, 0, 0};
static Button g_btnNext = {PIN_BTN_NEXT, 0, 0};
static portMUX_TYPE g_btnMux = portMUX_INITIALIZER_UNLOCKED;
#define BTN_QUIET_MS 30  // a press is the first falling edge after 30 ms without any edge

// "No background" image for GUIslice (1x1 monochrome, no pixel set). GUIslice
// clears the screen before a page is drawn; every page here covers the whole
// screen itself, so clearing would only cause a flash. Format: w, h, colour, bits
static unsigned char g_noBkgnd[] = {0, 1, 0, 1, 0, 0, 0, 0x00};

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
  return heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);  // NULL without PSRAM
}

static void* allocFast(size_t n) {
  return heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}

static void rdPage(GxCanvas& cv, const void* c, GxRect r) {
  (void)r;
  gxDrawPage(cv, *(const GxModel*)c);
}
static void rdSplash(GxCanvas& cv, const void* c, GxRect r) {
  (void)c;
  (void)r;
  gxDrawSplash(cv, g_splashMsg, g_splashProg, g_m.bgMode != 2 ? "PSRAM off - set Tools > PSRAM to OPI PSRAM" : NULL);
}
static void rdHeader(GxCanvas& cv, const void* c, GxRect r) { gxDrawHeader(cv, *(const GxModel*)c, r); }
static void rdCo2(GxCanvas& cv, const void* c, GxRect r) { gxDrawCo2Card(cv, *(const GxModel*)c, r); }
static void rdTemp(GxCanvas& cv, const void* c, GxRect r) { gxDrawMetricCard(cv, *(const GxModel*)c, r, GX_CARD_TEMP); }
static void rdRh(GxCanvas& cv, const void* c, GxRect r) { gxDrawMetricCard(cv, *(const GxModel*)c, r, GX_CARD_RH); }
static void rdVoc(GxCanvas& cv, const void* c, GxRect r) { gxDrawMetricCard(cv, *(const GxModel*)c, r, GX_CARD_VOC); }
static void rdTrends(GxCanvas& cv, const void* c, GxRect r) { gxDrawTrends(cv, *(const GxModel*)c, r); }
static void rdBoards(GxCanvas& cv, const void* c, GxRect r) { gxDrawBoards(cv, *(const GxModel*)c, r); }
static void rdSystem(GxCanvas& cv, const void* c, GxRect r) { gxDrawSystem(cv, *(const GxModel*)c, r); }

// One draw callback for every element: dispatch on the element ID.
// A page switch redraws all elements (GSLC_REDRAW_FULL) in creation order: the
// background element, which comes first, then draws the complete page in one
// pass and the others have nothing left to do.
static bool CbDraw(void* pvGui, void* pvElemRef, gslc_teRedrawType eRedraw) {
  bool full = (eRedraw == GSLC_REDRAW_FULL);
  gslc_tsGui* pGui = (gslc_tsGui*)(pvGui);
  gslc_tsElemRef* pElemRef = (gslc_tsElemRef*)(pvElemRef);
  gslc_tsElem* pElem = gslc_GetElemFromRef(pGui, pElemRef);
  if (pElem) {
    GxRect r = {pElem->rElem.x, pElem->rElem.y, (int16_t)pElem->rElem.w, (int16_t)pElem->rElem.h};
    GxDrawFn fn = NULL;
    switch (pElem->nId) {
      case E_EL_SPLASH: fn = rdSplash; break;
      case E_EL_HDR_MAIN:
      case E_EL_HDR_TRENDS:
      case E_EL_HDR_BOARDS:
      case E_EL_HDR_SYSTEM: fn = rdHeader; break;
      case E_EL_CO2: fn = rdCo2; break;
      case E_EL_TEMP: fn = rdTemp; break;
      case E_EL_RH: fn = rdRh; break;
      case E_EL_VOC: fn = rdVoc; break;
      case E_EL_TRENDS: fn = rdTrends; break;
      case E_EL_BOARDS: fn = rdBoards; break;
      case E_EL_SYSTEM: fn = rdSystem; break;
      default: fn = rdPage; break;  // page background
    }
    if (fn == rdPage || fn == rdSplash || !full) gxRender(r, fn, &g_m);
    if (pElem->nId >= 0 && pElem->nId < E_EL_COUNT) g_drawnAt[pElem->nId] = millis();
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
  gslc_PageAdd(&m_gui, E_PG_BOARDS, m_asBoardsElem, MAX_ELEM_BOARDS, m_asBoardsElemRef, MAX_ELEM_BOARDS);
  gslc_PageAdd(&m_gui, E_PG_SYSTEM, m_asSystemElem, MAX_ELEM_SYSTEM, m_asSystemElemRef, MAX_ELEM_SYSTEM);
  m_gui.sImgRefBkgnd = gslc_GetImageFromRam(g_noBkgnd, GSLC_IMGREF_FMT_RAW1);  // see g_noBkgnd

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

  addPanel(E_EL_BG_BOARDS, E_PG_BOARDS, kGxFull);
  addPanel(E_EL_HDR_BOARDS, E_PG_BOARDS, kGxHeader);
  addPanel(E_EL_BOARDS, E_PG_BOARDS, kGxBigCard);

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
  Serial.printf("[ATMOS] %s\n", msg);
#endif
}

// ------------------------------------------------
// Model update
// ------------------------------------------------
static void UpdateModel(uint32_t now) {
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
  g_m.vocWarmupS = snsVocWarmupLeft(S);
  g_m.vocSettling = S.vocValid && S.vocSamples < 120;

  // Collect the readings; the screen gets their averages
  GxReadings r;
  r.shtOk = S.shtValid;
  r.scdOk = S.scdValid;
  r.vocOk = S.vocValid;
  r.noxOk = S.noxValid;
  r.shtN = S.shtCount;
  r.scdN = S.scdCount;
  r.sgpN = S.sgpCount;
  r.shtT = S.shtT;
  r.shtRH = S.shtRH;
  r.scdT = S.scdT;
  r.scdRH = S.scdRH;
  r.co2 = S.co2;
  r.voc = (float)S.vocIdx;
  r.nox = (float)S.noxIdx;
  static uint32_t chipAt = 0;  // the thermometer inside the ESP32-S3, once a second
  static uint32_t chipN = 0;
  static float chipT = NAN;
  if (chipN == 0 || now - chipAt >= 1000U) {
    chipAt = now;
    chipN++;
    chipT = temperatureRead();
  }
  r.chipOk = chipT > -40.f && chipT < 125.f;  // false for NAN: no reading
  r.chipN = chipN;
  r.chipT = chipT;
  g_avg.feed(r);

  // 5 s history; every GX_SHOW_PERIOD_S all numbers are renewed in one go
  bool slot = false, tick = false;
  if (now - g_lastHist >= (uint32_t)GX_HIST_PERIOD_S * 1000U) {
    g_lastHist += (uint32_t)GX_HIST_PERIOD_S * 1000U;  // fixed grid, no drift
    if (now - g_lastHist >= (uint32_t)GX_HIST_PERIOD_S * 1000U) g_lastHist = now;
    slot = true;
    tick = (++g_histTicks % (GX_SHOW_PERIOD_S / GX_HIST_PERIOD_S)) == 0;
    gxPushHistory(g_m, g_avg, r);
  }
  const uint8_t fresh = gxPublish(g_m, g_avg, tick);
  if (slot) gxModelUpdateTrends(g_m);
  if (tick) g_lastShow = now;
  if (tick || fresh) g_showVersion++;
  if (fresh) {
    g_m.flashMask = fresh;
    g_flashAt = now;
  }
  const uint32_t since = now - g_flashAt;
  if (g_m.flashMask && since < FLASH_MS) {
    const float left = 1.f - (float)since / (float)FLASH_MS;
    g_m.flash = left * left;
  } else {
    g_m.flash = 0.f;
    g_m.flashMask = 0;
  }
  const uint32_t step = (now - g_lastShow) / ((uint32_t)GX_SHOW_PERIOD_S * 100U);
  g_m.avgStep = (uint8_t)(step > 10U ? 10U : step);

  g_m.uptimeS = (uint32_t)(esp_timer_get_time() / 1000000LL);  // 64-bit source: no reset after 49 days
  g_m.heapKB = ESP.getFreeHeap() / 1024U;
  g_m.psramKB = ESP.getFreePsram() / 1024U;
#if defined(ATMOS_CLOUD)
  AtmosCloudStatus cs;
  atmosCloudGetStatus(&cs);
  g_m.cloudSt = cs.state;
  g_m.cloudWhy = cs.why;
  g_m.cloudCode = cs.lastHttp;
  memcpy(g_m.cloudId, cs.id, sizeof(g_m.cloudId));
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
    case E_EL_HDR_BOARDS:
    case E_EL_HDR_SYSTEM:
      h = Mix(h, m.page);
      h = Mix(h, (int32_t)m.uptimeS);
      h = Mix(h, m.avgStep);
      h = Mix(h, Q(m.flash, 12.f));
      h = Mix(h, m.shtSt * 16 + m.scdSt * 4 + m.sgpSt);
      return h;
    case E_EL_CO2:
      h = Mix(h, (int32_t)g_showVersion);
      h = Mix(h, m.co2Valid * 4 + m.scdSt);
      h = Mix(h, m.co2Valid ? -1 : m.co2N);
      h = Mix(h, (m.flashMask & GX_NEW_CO2) ? Q(m.flash, 12.f) : 0);
      return h;
    case E_EL_TEMP:
    case E_EL_RH:
      h = Mix(h, (int32_t)g_showVersion);
      h = Mix(h, m.tValid * 16 + m.shtSt * 4 + m.scdSt);
      h = Mix(h, m.tValid ? -1 : m.thN);
      h = Mix(h, (m.flashMask & GX_NEW_TH) ? Q(m.flash, 12.f) : 0);
      return h;
    case E_EL_VOC:
      h = Mix(h, (int32_t)g_showVersion);
      h = Mix(h, m.vocValid * 4 + m.sgpSt);
      h = Mix(h, m.vocValid ? -1 : m.vocN);
      h = Mix(h, m.vocWarmupS);
      h = Mix(h, m.vocSettling);
      h = Mix(h, (m.flashMask & GX_NEW_VOC) ? Q(m.flash, 12.f) : 0);
      return h;
    case E_EL_TRENDS:
      h = Mix(h, (int32_t)g_showVersion);
      h = Mix(h, m.co2Valid * 4 + m.scdSt);
      h = Mix(h, m.co2Valid ? -1 : m.co2N);
      h = Mix(h, m.tValid);
      return h;
    case E_EL_BOARDS:
      h = Mix(h, (int32_t)g_showVersion);
      h = Mix(h, m.chipValid * 8 + m.scdBoardValid * 4 + m.roomValid * 2 + m.sgp41);
      h = Mix(h, m.runState);
      return h;
    case E_EL_SYSTEM:
      h = Mix(h, (int32_t)m.uptimeS);
      h = Mix(h, m.shtSt * 16 + m.scdSt * 4 + m.sgpSt);
      h = Mix(h, m.sgp41);
      h = Mix(h, m.foundN);
      h = Mix(h, m.sda * 64 + m.scl);
      h = Mix(h, m.vocWarmupS > 0);
      h = Mix(h, m.cloudSt * 16 + m.cloudWhy);
      h = Mix(h, m.thFromScd);
      return h;
    default: return 0;
  }
}

// Requests a redraw of at most one element per call, so that a single loop pass
// never draws the whole page and the sensors and buttons stay responsive.
// Elements that change all the time are also limited to a sensible rate.
static void FlagOne(uint32_t now) {
  static const uint8_t kFirst[4] = {E_EL_HDR_MAIN, E_EL_HDR_TRENDS, E_EL_HDR_BOARDS, E_EL_HDR_SYSTEM};
  static const uint8_t kCount[4] = {5, 2, 2, 2};
  static uint8_t next = 0;
  int first = kFirst[g_m.page], n = kCount[g_m.page];
  for (int k = 0; k < n; k++) {
    int id = first + (next + k) % n;
    uint32_t minMs = 66;
    if (id == E_EL_TRENDS || id == E_EL_BOARDS || id == E_EL_SYSTEM) minMs = 250;
    else if (id == first) minMs = 100;            // header: clock and LIVE dot
    if (g_m.bgMode == 0) minMs = minMs * 5 + 200;  // no background cache: drawing is slow
    if (now - g_drawnAt[id] < minMs) continue;
    uint32_t sig = Signature(id);
    if (sig == g_sig[id]) continue;
    g_sig[id] = sig;
    gslc_ElemSetRedraw(&m_gui, g_ref[id], GSLC_REDRAW_INC);
    next = (uint8_t)((next + k + 1) % n);
    return;
  }
}

static void GotoPage(int idx) {
  static const int16_t kPages[4] = {E_PG_MAIN, E_PG_TRENDS, E_PG_BOARDS, E_PG_SYSTEM};
  g_m.page = (uint8_t)idx;
  for (int id = 0; id < E_EL_COUNT; id++) g_sig[id] = Signature(id);
  gslc_SetPageCur(&m_gui, kPages[idx]);  // GUIslice redraws the whole page
}

// ------------------------------------------------
// Buttons
// ------------------------------------------------
static void ARDUINO_ISR_ATTR OnButton(void* arg) {
  Button* b = (Button*)arg;
  uint32_t now = millis();
  portENTER_CRITICAL_ISR(&g_btnMux);
  if (digitalRead(b->pin) == LOW && now - b->lastEdge >= BTN_QUIET_MS && b->presses < 3) b->presses = b->presses + 1;
  b->lastEdge = now;
  portEXIT_CRITICAL_ISR(&g_btnMux);
}

static int TakePresses(Button& b) {
  portENTER_CRITICAL(&g_btnMux);
  int n = b.presses;
  b.presses = 0;
  portEXIT_CRITICAL(&g_btnMux);
  return n;
}

// ------------------------------------------------
// Serial log (CSV, every 5 s)
// ------------------------------------------------
static void LogTick(uint32_t now) {
#if ATMOS_LOG
  if (now - g_lastLog < 5000) return;
#if defined(ATMOS_CLOUD)
  if (atmosCloudConsoleBusy()) return;  // do not cut a console reply in half
#endif
  g_lastLog = now;
  if (Serial.availableForWrite() < 200) return;  // no USB host is reading: skip the line
  Serial.printf("t=%.2f rh=%.2f co2=%.0f voc=%ld nox=%ld | sht=%u scd=%u sgp=%u%s err=%lu/%lu/%lu\n",
                (double)S.shtT, (double)S.shtRH, (double)S.co2, (long)S.vocIdx, (long)S.noxIdx, S.shtSt, S.scdSt,
                S.sgpSt, S.sgp41 ? "(41)" : "(40)", (unsigned long)S.shtErr, (unsigned long)S.scdErr,
                (unsigned long)S.sgpErr);
#else
  (void)now;
#endif
}

// ------------------------------------------------
// Wi-Fi uplink: hand over the values on the screen (never blocks)
// ------------------------------------------------
#if defined(ATMOS_CLOUD)
static void CloudTick(uint32_t now) {
  AtmosCloudSample c;
  memset(&c, 0, sizeof(c));
  c.thValid = g_m.tValid;
  c.co2Valid = g_m.co2Valid;
  c.vocValid = g_m.vocValid;
  c.noxValid = g_m.noxValid;
  c.tC = g_m.tC;
  c.rh = g_m.rh;
  c.co2 = g_m.co2;
  c.voc = g_m.voc;
  c.nox = g_m.nox;
  c.shtSt = g_m.shtSt;
  c.scdSt = g_m.scdSt;
  c.sgpSt = g_m.sgpSt;
  c.sgp41 = g_m.sgp41;
  c.uptimeS = g_m.uptimeS;
  c.chipValid = g_m.chipValid;
  c.chipC = g_m.chipC;
  c.scdBoardValid = g_m.scdBoardValid;
  c.scdBoardC = g_m.scdBoardC;
  c.runH = g_m.runState == GX_RUN_STEADY ? 24 : (g_m.runState == GX_RUN_RISING ? (int8_t)gxClampf(g_m.runH + 0.5f, 1.f, 23.f) : (g_m.runState == GX_RUN_TOO_HOT ? 0 : -1));
  atmosCloudLoop(now, c);
}
#endif

// ------------------------------------------------
// Arduino
// ------------------------------------------------
void setup() {
  pinMode(PIN_POWER_ON, OUTPUT);
  digitalWrite(PIN_POWER_ON, HIGH);
  pinMode(PIN_BTN_PREV, INPUT_PULLUP);
  pinMode(PIN_BTN_NEXT, INPUT_PULLUP);

#if ATMOS_LOG
#if ARDUINO_USB_MODE
  Serial.setTxBufferSize(1024);  // room for a few log lines (before begin)
#endif
#if defined(ATMOS_CLOUD)
  Serial.setRxBufferSize(1024);  // set-up commands typed or pasted in one go
#endif
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);  // drop log text instead of waiting when nobody reads it
  gslc_InitDebug(&DebugOut);
#endif

  gxModelInit(g_m);
  if (!InitGUIslice()) return;  // loop() keeps reporting it
  g_tft = (TFT_eSPI*)gslc_GetDriverDisp(&m_gui);
  g_tft->fillScreen(TFT_BLACK);  // hide random panel RAM while the background is built

  gxSetPushFn(pushToTft);
  gxSetAllocFn(allocPsram, allocFast);
  if (!gxRendererInit()) return;
  gxBuildSpaceCache();  // ~0.4 MB in PSRAM, or a compact copy in internal RAM
  g_m.bgMode = (uint8_t)gxBgCacheMode();
  g_ready = true;

  gslc_SetPageCur(&m_gui, E_PG_BOOT);
  Splash("starting sensors...", 0.08f);
  while (millis() < 1200) delay(10);  // SCD41 needs up to 1 s after power-up

  snsBegin(S, Splash);
#if ATMOS_LOG
  Serial.printf("[ATMOS] I2C SDA=%d SCL=%d, found:", S.sda, S.scl);
  for (int i = 0; i < S.foundN; i++) Serial.printf(" 0x%02X", S.found[i]);
  Serial.printf("\n[ATMOS] SHT45=%u SCD41=%u SGP4x=%u (%s, feature 0x%04X)  background cache %u\n", S.shtSt, S.scdSt, S.sgpSt,
                S.sgp41 ? "SGP41" : "SGP40", S.sgpFeature, g_m.bgMode);
#endif
#if defined(ATMOS_CLOUD)
  atmosCloudBegin();
#endif
  delay(300);
  attachInterruptArg(PIN_BTN_PREV, OnButton, &g_btnPrev, CHANGE);
  attachInterruptArg(PIN_BTN_NEXT, OnButton, &g_btnNext, CHANGE);
  g_avg.clear();
  g_lastTick = g_lastHist = g_lastShow = millis();
  UpdateModel(millis());
  GotoPage(0);
}

void loop() {
  if (!g_ready) {
#if ATMOS_LOG
    Serial.println("[ATMOS] display start-up failed (out of memory or wrong GUIslice/TFT_eSPI setup)");
#endif
    delay(2000);
    return;
  }
  uint32_t now = millis();
  snsPoll(S, now);

  int step = TakePresses(g_btnNext) - TakePresses(g_btnPrev);
  if (step != 0) GotoPage((g_m.page + step + 9) % 3);

  if (now - g_lastTick >= 33) UpdateModel(now);  // often enough for the blink (~30 fps)
  FlagOne(now);
  gslc_Update(&m_gui);
#if defined(ATMOS_CLOUD)
  CloudTick(now);
#endif
  LogTick(now);
}
