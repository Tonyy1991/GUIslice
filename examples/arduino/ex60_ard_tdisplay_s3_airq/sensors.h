// =============================================================================
// sensors.h - Sensirion SHT45 + SCD41 + SGP40/SGP41 on one I2C bus
//             (GUIslice ex60, raw I2C protocol, non-blocking scheduler)
//
// Facts used here come from Sensirion's official drivers / datasheets:
//  - CRC-8: polynomial 0x31, init 0xFF, over every 2-byte word
//  - SHT45  @0x44 (0x45 variant): 0xFD high precision, wait 10 ms, 6 bytes
//           T = -45 + 175*S/65535, RH = -6 + 125*S/65535 (crop to 0..100)
//  - SCD41  @0x62: boot = wake_up(0x36F6, NACK ok, 30 ms) -> stop(0x3F86,
//           500 ms) -> reinit(0x3646, 30 ms) -> serial(0x3682) -> start
//           periodic(0x21B1). Every 5 s: data_ready(0xE4B8, (w & 0x07FF)!=0)
//           then read(0xEC05, 9 bytes): CO2 ppm, T, RH. SCL <= 100 kHz.
//  - SGP4x  @0x59: SGP40 measure 0x260F (30 ms, 1 word);
//           SGP41 conditioning 0x2612 (50 ms, 1 word), then measure 0x2619
//           (50 ms, SRAW_VOC + SRAW_NOX); heater off 0x3615 (1 ms, SGP40 and
//           SGP41: "turns the hotplate off and stops the measurement.
//           Subsequently, the sensor enters the idle mode").
//           Arguments: RH ticks (%RH*65535/100) then T ticks
//           ((T+45)*65535/175), each + CRC.
//           Sampled at exactly 1 Hz and fed to Sensirion's Gas Index
//           Algorithm (VOC index 1..500, NOx index 1..500, 0 = warming up).
//
// SGP41 NOx conditioning. Sensirion's SGP41 driver README: "After each restart
// of the sensor or when the hotplates have been switched off, the conditioning
// command must be called from idle mode. [...] It is recommended to execute
// the conditioning for 10s, but 10s must not be exceeded to avoid damage to
// the sensing material."
//  - snsSgpInit() first sends heater-off, so a conditioning period that a
//    previous MCU run left open is ended and the chip is idle.
//  - The window is wall-clock bound: it opens with the first 0x2612 the chip
//    ACKs, 0x2612 is only sent while (now - start) < 8500 ms and never more
//    than 9 times in total, then 0x2619 is sent whatever the reads returned
//    (nominally 9 s after the first conditioning command).
//  - It is never re-armed for a detected sensor (not by read errors, not by the
//    SGP40/SGP41 command-set fallback, not after an outage). A sensor that
//    comes back after an error is measured without conditioning.
//  - If the command that ends the window is not ACKed, 0x2619 / 0x3615 are
//    retried every 100 ms instead of waiting for the next 1 Hz tick.
//
// Blocking behaviour (see snsPoll): every I2C transaction goes through four
// primitives that measure how long the Wire call took. After a transaction
// that was slow (>= 10 ms, or Wire reported a timeout) nothing else is put on
// the bus in the same snsPoll() call, and after a long hang (>= 100 ms) or two
// slow transactions in a row the bus is left alone for a hold time. One
// snsPoll() call therefore never contains more than one slow transaction.
// =============================================================================
#pragma once

#include <Arduino.h>
#include <Wire.h>

#if defined(__has_include)
#if !__has_include(<VOCGasIndexAlgorithm.h>)
#error "Missing library: install 'Sensirion Gas Index Algorithm' from the Arduino Library Manager"
#endif
#endif
#include <VOCGasIndexAlgorithm.h>
#include <NOxGasIndexAlgorithm.h>

// ---------------------------------------------------------------------------
// Options
// ---------------------------------------------------------------------------
#ifndef SNS_I2C_HZ
#define SNS_I2C_HZ 100000  // SCD41 datasheet: SCL max 100 kHz
#endif
#ifndef SNS_SHT_PERIOD_MS
#define SNS_SHT_PERIOD_MS 1000  // SHT45 once a second (busy 8 ms per second: self-heating is negligible)
#endif
#ifndef SNS_AMBIENT_PRESSURE_PA
#define SNS_AMBIENT_PRESSURE_PA 0  // 0 = keep SCD41 default (101300 Pa); else e.g. 95000
#endif

// Wire transaction timeout. The longest frame used here is a 9-byte read:
// (1 address + 9 data bytes) * 9 clocks = 90 clocks = 0.9 ms at 100 kHz.
// Every read is issued only after the maximum execution time of its command
// (fixed waits, as in Sensirion's drivers), so no sensor has a reason to hold
// SCL; the SHT4x driver states "measurements without clock stretching only"
// and the SCD4x answers a read without data with a NACK. 20 ms is therefore
// more than 20 frames long, yet short enough that a dead bus costs little.
//  - arduino-esp32 3.x / 4.x (IDF i2c_master driver): the value is the wait for
//    the bus lock and for the completion event of the transaction.
//  - arduino-esp32 2.0.x (IDF 4.4 legacy driver): the value only limits the
//    wait for the driver mutex; i2c_master_cmd_begin() waits at least
//    I2C_CMD_ALIVE_INTERVAL_TICK = 1000 ms for the controller, so a transaction
//    during which the controller raises no interrupt blocks for 1 s whatever
//    is set here. See SNS_I2C_HW_TIMEOUT_EXP and the bus guard below.
#ifndef SNS_I2C_TIMEOUT_MS
#define SNS_I2C_TIMEOUT_MS 20
#endif
#ifndef SNS_HAVE_WIRE_TIMEOUT
#if defined(ARDUINO_ARCH_ESP32)
#define SNS_HAVE_WIRE_TIMEOUT 1  // TwoWire::setTimeOut(uint16_t ms) exists in 2.0.14, 3.3.5 and 4.0.0
#else
#define SNS_HAVE_WIRE_TIMEOUT 0
#endif
#endif

// arduino-esp32 2.0.x on the ESP32-S3 only: hardware SCL timeout of the I2C
// controller as an exponent, 2^n I2C source clock cycles (IDF 4.4 hal/esp32s3
// i2c_ll_set_tout: "2^tout in core clock cycle"). The core sets the maximum
// (n = 31, about 54 s at 40 MHz), IDF's own default for 100 kHz is n = 12
// (0.1 ms). n = 20 is about 26 ms. 0 = leave the core's value untouched.
#ifndef SNS_I2C_HW_TIMEOUT_EXP
#define SNS_I2C_HW_TIMEOUT_EXP 20
#endif
#if defined(ARDUINO_ARCH_ESP32) && defined(CONFIG_IDF_TARGET_ESP32S3) && defined(ESP_ARDUINO_VERSION_MAJOR)
#if (ESP_ARDUINO_VERSION_MAJOR == 2) && (SNS_I2C_HW_TIMEOUT_EXP > 0)
#include "driver/i2c.h"
#define SNS_LEGACY_S3_I2C 1
#endif
#endif
#ifndef SNS_LEGACY_S3_I2C
#define SNS_LEGACY_S3_I2C 0
#endif

#ifndef SNS_RESCAN_MS
#define SNS_RESCAN_MS 2500  // hot-plug / bus re-detection tick
#endif

#define SNS_ADDR_SHT45 0x44
#define SNS_ADDR_SHT45_ALT 0x45
#define SNS_ADDR_SGP4X 0x59
#define SNS_ADDR_SCD41 0x62

// Bus guard
#define SNS_BUS_SLOW_MS 10    // a transaction this slow is not normal (a 9-byte frame takes 0.9 ms)
#define SNS_BUS_LONG_MS 100   // a transaction this slow is a hang of the driver
#define SNS_BUS_HOLD_MS 1000  // bus left alone for this long (x2, x4, x8 while long hangs repeat)

// SGP41 conditioning
#define SNS_SGP_COND_MS 8500          // 0x2612 only while (now - first ACKed 0x2612) < this
#define SNS_SGP_COND_CMDS 9           // and never more than this many 0x2612 per detected sensor
#define SNS_SGP_COND_END_MS 9000      // an open window is closed at this age at the latest (plus caller latency)
#define SNS_SGP_COND_URGENT_MS 10500  // until then the closing command is retried fast and skips the bus hold
#define SNS_SGP_COND_RETRY_MS 100
#define SNS_SGP_COND_RETRY_SLOW_MS 400  // ... when the attempt hung >= SNS_BUS_LONG_MS (keeps the caller responsive)
#define SNS_SGP_STALE_MS 600000UL     // algorithm state is not reused after > 10 min without samples
#define SNS_VOC_BLACKOUT_SAMPLES 47   // Gas Index Algorithm: 46 samples return 0, the 47th is the first index

enum { SNS_ABSENT = 0, SNS_INIT = 1, SNS_OK = 2, SNS_ERROR = 3 };  // == GxSensorState

// AirSensors::sgpCond
enum {
  SNS_COND_NONE = 0,     // nothing decided yet (SGP40 command set)
  SNS_COND_ARMED = 1,    // SGP41, chip idle: one conditioning window may be started
  SNS_COND_RUNNING = 2,  // window open since sgpCondAt (first ACKed 0x2612)
  SNS_COND_EXIT = 3,     // window over or aborted: an ACKed 0x2619 / 0x3615 is still owed
  SNS_COND_DONE = 4      // finished, never again for this sensor
};

// I2C pin candidates tried at boot (SDA, SCL).
//  1) T-Display-S3 4-pin JST-SH connector "G 3V 43 44" (Qwiic order: SDA=43, SCL=44)
//  2) same pins swapped (in case a cable crosses SDA/SCL)
//  3) header I2C bus IIC_SDA=18 / IIC_SCL=17 (has 10K pull-ups on the board)
//  4) same pins swapped
#define SNS_PIN_PAIRS 4
static const int8_t kSnsPins[SNS_PIN_PAIRS][2] = {{43, 44}, {44, 43}, {18, 17}, {17, 18}};

struct AirSensors {
  // bus
  int sda, scl;
  uint8_t found[16];
  uint8_t foundN;

  // per-sensor state
  uint8_t shtSt, scdSt, sgpSt;
  uint8_t shtAddr;
  bool sgp41;
  uint8_t sgpMode;  // command set in use: 1 = SGP40, 2 = SGP41
  uint32_t shtSerial;
  uint64_t scdSerial, sgpSerial;
  uint16_t sgpFeature;

  // latest values
  bool shtValid;
  float shtT, shtRH;
  bool scdValid;  // CO2 + SCD41's own T/RH
  float co2, scdT, scdRH;
  bool vocValid, noxValid;
  int32_t vocIdx, noxIdx;
  uint16_t srawVoc, srawNox;
  uint32_t vocSamples;  // index evaluations since (re)start
  uint32_t shtCount, scdCount, sgpCount;  // successful reads
  uint32_t shtErr, scdErr, sgpErr;        // failed transactions (total)
  uint32_t busErr;                        // transactions that were slow (>= 10 ms) or timed out (total)

  // scheduler (internal)
  uint8_t shtPhase, sgpPhase;
  uint32_t shtNext, shtCmdAt, scdNext, sgpNext, sgpCmdAt, rescanNext;
  uint8_t shtFail, scdFail, sgpFail;
  uint32_t scdStartAt, scdLastData;

  // SCD41 start-up sequence (internal)
  uint8_t scdBoot;  // 0 = not running, 1..4 = step
  bool scdBootOk;
  uint32_t scdBootAt;

  // SGP4x (internal)
  bool sgpIdent;        // feature set 0x202F identified the chip: sgpMode is final
  bool sgpAnchor;       // 1 Hz grid started
  bool sgpStale;        // > 10 min without a sample: restart the algorithms with the next one
  uint8_t sgpCond;      // SNS_COND_*
  uint8_t sgpCondLeft;  // 0x2612 commands that may still be sent
  uint8_t sgpWait;      // ms to wait for the answer to the last command
  uint32_t sgpCondAt;   // start of the conditioning window
  uint32_t sgpLastOkAt;

  // bus re-detection while no bus is known (internal)
  uint8_t rescanPair;
  uint8_t pairSkip[SNS_PIN_PAIRS], pairPenalty[SNS_PIN_PAIRS];
};

static VOCGasIndexAlgorithm g_snsVoc;
static NOxGasIndexAlgorithm g_snsNox;

// ---------------------------------------------------------------------------
// Bus guard: bounds the time lost on a bus that hangs
//  - slow transaction (>= SNS_BUS_SLOW_MS or timeout): no further transaction
//    in this snsPoll() call. Sensors whose turn has not come yet are simply
//    served in the next call, nothing is lost.
//  - long hang (>= SNS_BUS_LONG_MS), or the second slow transaction in a row:
//    the bus is on hold, transactions fail without touching the bus until the
//    hold time is over (the sensors then show SNS_ERROR as they should).
//  - the first transaction that completes normally ends all of that.
// ---------------------------------------------------------------------------
struct SnsBusGuard {
  bool skip;        // a transaction of the current snsPoll() call was slow
  bool hold;        // no transaction is started before 'until'
  uint8_t slowRun;  // slow transactions in a row
  uint8_t level;    // long hangs in a row (0..3): hold time = SNS_BUS_HOLD_MS << level
  uint32_t until;
  uint32_t faults;  // slow / timed-out transactions (total)
  uint32_t lastMs;  // duration of the last one
};
static SnsBusGuard g_snsBus;

static inline void snsBusReset() {
  g_snsBus.skip = false;
  g_snsBus.hold = false;
  g_snsBus.slowRun = 0;
  g_snsBus.level = 0;
}

// false: the caller must not start a transaction now
static inline bool snsBusOpen(bool force) {
  if (force) return true;
  if (g_snsBus.skip) return false;
  if (!g_snsBus.hold) return true;
  if ((int32_t)(millis() - g_snsBus.until) < 0) return false;
  g_snsBus.hold = false;
  return true;
}

// Called after every transaction with the time it was started
static inline void snsBusDone(uint32_t t0, bool timedOut) {
  const uint32_t t1 = millis();
  const uint32_t dt = t1 - t0;
  if (!timedOut && dt < SNS_BUS_SLOW_MS) {  // the controller finished the frame: the bus is alive
    g_snsBus.hold = false;
    g_snsBus.slowRun = 0;
    g_snsBus.level = 0;
    return;
  }
  g_snsBus.faults++;
  g_snsBus.lastMs = dt;
  g_snsBus.skip = true;
  if (g_snsBus.slowRun < 255) g_snsBus.slowRun++;
  uint32_t holdMs = 0;
  if (dt >= SNS_BUS_LONG_MS) {
    holdMs = (uint32_t)SNS_BUS_HOLD_MS << g_snsBus.level;
    if (g_snsBus.level < 3) g_snsBus.level++;
  } else if (g_snsBus.slowRun >= 2) {
    holdMs = SNS_BUS_HOLD_MS;
  }
  if (holdMs) {
    const uint32_t until = t1 + holdMs;
    if (!g_snsBus.hold || (int32_t)(until - g_snsBus.until) > 0) g_snsBus.until = until;
    g_snsBus.hold = true;
  }
}

// ---------------------------------------------------------------------------
// Low level
// ---------------------------------------------------------------------------
static uint8_t snsCrc8(const uint8_t* d, int n) {
  uint8_t crc = 0xFF;
  for (int i = 0; i < n; i++) {
    crc ^= d[i];
    for (int b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x31) : (uint8_t)(crc << 1);
  }
  return crc;
}

// Starts Wire on a pin pair with the timeouts used by this driver
static bool snsBusStart(int sda, int scl) {
  if (!Wire.begin(sda, scl, (uint32_t)SNS_I2C_HZ)) return false;
#if SNS_HAVE_WIRE_TIMEOUT
  Wire.setTimeOut((uint16_t)SNS_I2C_TIMEOUT_MS);
#endif
#if SNS_LEGACY_S3_I2C
  i2c_set_timeout((i2c_port_t)0, SNS_I2C_HW_TIMEOUT_EXP);  // Wire is I2C port 0
#endif
  snsBusReset();
  return true;
}

static bool snsProbe(uint8_t addr) {
  if (!snsBusOpen(false)) return false;
  const uint32_t t0 = millis();
  Wire.beginTransmission(addr);
  const uint8_t e = Wire.endTransmission();
  snsBusDone(t0, e == 5);
  return e == 0;
}

static bool snsCmd8(uint8_t addr, uint8_t cmd) {
  if (!snsBusOpen(false)) return false;
  const uint32_t t0 = millis();
  Wire.beginTransmission(addr);
  Wire.write(cmd);
  const uint8_t e = Wire.endTransmission();
  snsBusDone(t0, e == 5);
  return e == 0;
}

// 16-bit command followed by n argument words (each with CRC).
// force: send even while the bus is on hold (only for ending an SGP41 conditioning).
static bool snsCmd16(uint8_t addr, uint16_t cmd, const uint16_t* args = NULL, int nArgs = 0, bool force = false) {
  if (!snsBusOpen(force)) return false;
  const uint32_t t0 = millis();
  Wire.beginTransmission(addr);
  Wire.write((uint8_t)(cmd >> 8));
  Wire.write((uint8_t)(cmd & 0xFF));
  for (int i = 0; i < nArgs; i++) {
    uint8_t w[2] = {(uint8_t)(args[i] >> 8), (uint8_t)(args[i] & 0xFF)};
    Wire.write(w[0]);
    Wire.write(w[1]);
    Wire.write(snsCrc8(w, 2));
  }
  const uint8_t e = Wire.endTransmission();
  snsBusDone(t0, e == 5);
  return e == 0;
}

// Read n words (2 bytes + CRC each). Returns false on short read / CRC error.
static bool snsReadWords(uint8_t addr, uint16_t* out, int n) {
  if (!snsBusOpen(false)) return false;
  const size_t len = (size_t)n * 3;
  const uint32_t t0 = millis();
  size_t got = Wire.requestFrom((uint16_t)addr, len, true);
  snsBusDone(t0, false);
  if (got != len) {
    while (Wire.available()) Wire.read();
    return false;
  }
  bool ok = true;
  for (int i = 0; i < n; i++) {
    uint8_t b[3];
    for (int k = 0; k < 3; k++) b[k] = (uint8_t)Wire.read();
    if (snsCrc8(b, 2) != b[2]) ok = false;
    out[i] = (uint16_t)((b[0] << 8) | b[1]);
  }
  return ok;
}

static inline uint16_t snsRhTicks(float rh) {
  if (rh < 0.f) rh = 0.f;
  if (rh > 100.f) rh = 100.f;
  return (uint16_t)(rh * 65535.f / 100.f + 0.5f);
}
static inline uint16_t snsTTicks(float t) {
  if (t < -45.f) t = -45.f;
  if (t > 129.f) t = 129.f;
  return (uint16_t)((t + 45.f) * 65535.f / 175.f + 0.5f);
}

// Adds an address to the sorted "found on the bus" list (no bus traffic)
static void snsFoundAdd(AirSensors& s, uint8_t addr) {
  uint8_t i = 0;
  while (i < s.foundN && s.found[i] < addr) i++;
  if (i < s.foundN && s.found[i] == addr) return;
  if (s.foundN >= sizeof(s.found)) return;
  for (uint8_t k = s.foundN; k > i; k--) s.found[k] = s.found[k - 1];
  s.found[i] = addr;
  s.foundN++;
}

// ---------------------------------------------------------------------------
// Bus detection
// ---------------------------------------------------------------------------
static int snsCountKnown() {
  int n = 0;
  if (snsProbe(SNS_ADDR_SHT45) || snsProbe(SNS_ADDR_SHT45_ALT)) n++;
  if (snsProbe(SNS_ADDR_SGP4X)) n++;
  if (snsProbe(SNS_ADDR_SCD41)) n++;
  return n;
}

// Starts the bus on candidate i and counts the known sensors that answer
// (at most 4 probes; after a slow probe the bus guard skips the others).
// Wire stays started on that pair. -1: the bus could not be started.
static int snsTryPair(int i) {
  Wire.end();
  if (!snsBusStart((int)kSnsPins[i][0], (int)kSnsPins[i][1])) return -1;
  delay(2);
  return snsCountKnown();
}

// Makes candidate i the sensor bus and lists everything that answers on it
// (diagnostics page). restart = false: Wire already runs on that pair.
static bool snsAdoptPair(AirSensors& s, int i, bool restart) {
  if (restart) {
    Wire.end();
    if (!snsBusStart((int)kSnsPins[i][0], (int)kSnsPins[i][1])) {
      s.sda = s.scl = -1;
      s.foundN = 0;
      return false;
    }
    delay(2);
  }
  s.sda = kSnsPins[i][0];
  s.scl = kSnsPins[i][1];
  s.foundN = 0;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    if (snsProbe(a) && s.foundN < sizeof(s.found)) s.found[s.foundN++] = a;
  }
  return true;
}

// Boot: tries each pin pair and keeps the one where most known sensors answer.
static bool snsDetectBus(AirSensors& s) {
  int best = -1, bestN = 0;
  for (int i = 0; i < SNS_PIN_PAIRS; i++) {
    int n = snsTryPair(i);
    if (n > bestN) {
      bestN = n;
      best = i;
    }
    if (n == 3) break;  // all three found, stop searching
  }
  if (best < 0) {
    Wire.end();
    s.sda = s.scl = -1;
    s.foundN = 0;
    return false;
  }
  return snsAdoptPair(s, best, true);
}

// ---------------------------------------------------------------------------
// SHT45
// ---------------------------------------------------------------------------
static bool snsShtInit(AirSensors& s) {
  s.shtSt = SNS_ABSENT;
  s.shtValid = false;
  uint8_t addr = 0;
  if (snsProbe(SNS_ADDR_SHT45)) addr = SNS_ADDR_SHT45;
  else if (snsProbe(SNS_ADDR_SHT45_ALT)) addr = SNS_ADDR_SHT45_ALT;
  if (!addr) return false;
  s.shtAddr = addr;
  s.shtSt = SNS_INIT;
  snsFoundAdd(s, addr);
  snsCmd8(addr, 0x94);  // soft reset (sensor-specific, not the bus-wide general call)
  delay(10);
  uint16_t w[2];
  if (snsCmd8(addr, 0x89)) {  // read serial number
    delay(10);
    if (snsReadWords(addr, w, 2)) s.shtSerial = ((uint32_t)w[0] << 16) | w[1];
  }
  s.shtPhase = 0;
  s.shtNext = millis();
  s.shtFail = 0;
  return true;
}

// One failed SHT45 transaction. After three in a row the last values are no
// longer used (display and SGP compensation fall back to the SCD41).
static void snsShtFailed(AirSensors& s) {
  s.shtErr++;
  if (s.shtFail < 255) s.shtFail++;
  if (s.shtFail >= 3) {
    s.shtSt = SNS_ERROR;
    s.shtValid = false;
  }
}

static void snsShtPoll(AirSensors& s, uint32_t now) {
  if (s.shtSt == SNS_ABSENT) return;
  if (s.shtPhase == 0) {
    if ((int32_t)(now - s.shtNext) < 0) return;
    s.shtNext += SNS_SHT_PERIOD_MS;
    if ((int32_t)(now - s.shtNext) > 0) s.shtNext = now + SNS_SHT_PERIOD_MS;
    if (snsCmd8(s.shtAddr, 0xFD)) {  // measure T & RH, high precision, no heater
      s.shtCmdAt = millis();
      s.shtPhase = 1;
    } else {
      snsShtFailed(s);
    }
    return;
  }
  if ((int32_t)(now - s.shtCmdAt) < 11) return;  // max conversion time ~8.2 ms, drivers wait 10 ms
  s.shtPhase = 0;
  uint16_t w[2];
  if (snsReadWords(s.shtAddr, w, 2)) {
    float t = -45.f + 175.f * (float)w[0] / 65535.f;
    float rh = -6.f + 125.f * (float)w[1] / 65535.f;
    if (rh < 0.f) rh = 0.f;
    if (rh > 100.f) rh = 100.f;
    s.shtT = t;
    s.shtRH = rh;
    s.shtValid = true;
    s.shtCount++;
    s.shtFail = 0;
    s.shtSt = SNS_OK;
  } else {
    snsShtFailed(s);
    if (s.shtFail >= 3) snsCmd8(s.shtAddr, 0x94);  // try a soft reset
  }
}

// ---------------------------------------------------------------------------
// SCD41
// ---------------------------------------------------------------------------
// The start-up sequence takes about 565 ms (stop_periodic_measurement alone
// needs 500 ms). It runs as a step machine so that a hot-plugged or restarted
// sensor does not stall the caller; snsBegin() simply loops over it.
static void snsScdStart(AirSensors& s) {
  s.scdValid = false;
  // A sensor in power-down mode does not ACK its address; wake_up first.
  // The sensor never ACKs this command, the result is ignored.
  snsCmd16(SNS_ADDR_SCD41, 0x36F6);
  s.scdBoot = 1;
  s.scdBootAt = millis();
}

// One step; returns true while the sequence is still running
static bool snsScdStep(AirSensors& s) {
  const uint32_t el = millis() - s.scdBootAt;
  switch (s.scdBoot) {
    case 1:  // wake_up: 30 ms
      if (el < 31) return true;
      if (!snsProbe(SNS_ADDR_SCD41)) {
        s.scdSt = SNS_ABSENT;
        s.scdBoot = 0;
        return false;
      }
      s.scdSt = SNS_INIT;
      snsFoundAdd(s, SNS_ADDR_SCD41);
      snsCmd16(SNS_ADDR_SCD41, 0x3F86);  // stop periodic measurement (it keeps running across MCU resets)
      s.scdBoot = 2;
      break;
    case 2:  // stop_periodic_measurement: 500 ms
      if (el < 501) return true;
      snsCmd16(SNS_ADDR_SCD41, 0x3646);  // reinit (reload settings from EEPROM)
      s.scdBoot = 3;
      break;
    case 3:  // reinit: 30 ms
      if (el < 31) return true;
      s.scdBootOk = snsCmd16(SNS_ADDR_SCD41, 0x3682);  // serial number
      s.scdBoot = 4;
      break;
    default: {  // get_serial_number: 1 ms
      if (el < 2) return true;
      uint16_t w[3];
      if (s.scdBootOk && snsReadWords(SNS_ADDR_SCD41, w, 3)) {
        s.scdSerial = ((uint64_t)w[0] << 32) | ((uint64_t)w[1] << 16) | w[2];
      } else {
        s.scdSt = SNS_ERROR;
      }
      if (!snsCmd16(SNS_ADDR_SCD41, 0x21B1)) {  // start periodic measurement (5 s)
        s.scdSt = SNS_ERROR;
        s.scdErr++;
      }
#if SNS_AMBIENT_PRESSURE_PA > 0
      delay(2);
      uint16_t p = (uint16_t)(SNS_AMBIENT_PRESSURE_PA / 100);  // allowed during periodic mode
      snsCmd16(SNS_ADDR_SCD41, 0xE000, &p, 1);
#endif
      const uint32_t t = millis();
      s.scdStartAt = t;
      s.scdLastData = 0;
      s.scdCount = 0;
      s.scdNext = t + 1000;
      s.scdFail = 0;
      s.scdBoot = 0;
      return false;
    }
  }
  s.scdBootAt = millis();
  return true;
}

static void snsScdPoll(AirSensors& s, uint32_t now) {
  if (s.scdBoot) {
    snsScdStep(s);
    return;
  }
  if (s.scdSt == SNS_ABSENT) return;
  if ((int32_t)(now - s.scdNext) < 0) return;
  s.scdNext = now + 1000;  // poll data-ready once a second (new data every 5 s)
  uint16_t w[3];
  bool ok = snsCmd16(SNS_ADDR_SCD41, 0xE4B8);  // get_data_ready_status
  if (ok) {
    delay(2);
    ok = snsReadWords(SNS_ADDR_SCD41, w, 1);
  }
  if (!ok) {
    s.scdErr++;
    if (s.scdFail < 255) s.scdFail++;
    if (s.scdFail >= 5) {  // 5 queries in a row without answer
      s.scdSt = SNS_ERROR;
      s.scdValid = false;
      if (s.scdFail >= 15) snsScdStart(s);  // ~15 s without answer: restart the sensor
    }
    return;
  }
  s.scdFail = 0;
  if ((w[0] & 0x07FF) == 0) {
    // no new data yet (one sample every 5 s); detect a stalled sensor
    uint32_t since = now - (s.scdCount ? s.scdLastData : s.scdStartAt);
    if (since > 30000) {
      s.scdSt = SNS_ERROR;
      s.scdValid = false;
    }
    if (since > 60000) snsScdStart(s);  // restart periodic measurement
    return;
  }
  ok = snsCmd16(SNS_ADDR_SCD41, 0xEC05);  // read_measurement
  if (ok) {
    delay(2);
    ok = snsReadWords(SNS_ADDR_SCD41, w, 3);
  }
  if (!ok) {
    s.scdErr++;  // the sample is lost (the sensor clears it on read-out); the stall check above covers repeats
    return;
  }
  if (w[0] == 0) return;  // CO2 = 0 is not a valid sample (seen right after start)
  s.co2 = (float)w[0];
  s.scdT = -45.f + 175.f * (float)w[1] / 65535.f;
  s.scdRH = 100.f * (float)w[2] / 65535.f;
  s.scdValid = true;
  s.scdCount++;
  s.scdLastData = now;
  s.scdSt = SNS_OK;
}

// ---------------------------------------------------------------------------
// SGP40 / SGP41
// ---------------------------------------------------------------------------
static void snsSgpStartAlgorithms(AirSensors& s) {
  g_snsVoc.reset();
  g_snsNox.reset();
  s.vocSamples = 0;
  s.vocValid = s.noxValid = false;
  s.vocIdx = s.noxIdx = 0;
}

static bool snsSgpInit(AirSensors& s) {
  s.sgpSt = SNS_ABSENT;
  // Heater off before anything else (valid for SGP40 and SGP41): ends a
  // measurement or conditioning period that is still running from before an
  // MCU reset and puts the chip into idle mode.
  const bool idle = snsCmd16(SNS_ADDR_SGP4X, 0x3615);
  if (!idle && !snsProbe(SNS_ADDR_SGP4X)) return false;
  delay(2);
  s.sgpSt = SNS_INIT;
  snsFoundAdd(s, SNS_ADDR_SGP4X);
  uint16_t w[3];
  if (snsCmd16(SNS_ADDR_SGP4X, 0x3682)) {  // serial number (SGP40 and SGP41)
    delay(2);
    if (snsReadWords(SNS_ADDR_SGP4X, w, 3)) s.sgpSerial = ((uint64_t)w[0] << 32) | ((uint64_t)w[1] << 16) | w[2];
  }
  // Feature set (0x202F, as used by ESPHome): & 0x1FF -> 0x20 SGP40, 0x40 SGP41
  s.sgpMode = 0;
  s.sgpFeature = 0;
  if (snsCmd16(SNS_ADDR_SGP4X, 0x202F)) {
    delay(2);
    if (snsReadWords(SNS_ADDR_SGP4X, w, 1)) {
      s.sgpFeature = w[0];
      uint16_t f = w[0] & 0x1FF;
      if (f == 0x0040) s.sgpMode = 2;
      else if (f == 0x0020) s.sgpMode = 1;
    }
  }
  s.sgpIdent = (s.sgpMode != 0);
  if (!s.sgpIdent) s.sgpMode = 1;  // unknown: start with the SGP40 command set
  s.sgp41 = (s.sgpMode == 2);
  s.sgpCondLeft = SNS_SGP_COND_CMDS;
  s.sgpCondAt = millis();
  if (idle) {
    s.sgpCond = s.sgp41 ? SNS_COND_ARMED : SNS_COND_NONE;  // SGP41: NOx conditioning once, from idle mode
  } else if (s.sgpIdent && !s.sgp41) {
    s.sgpCond = SNS_COND_DONE;  // SGP40: has no conditioning
  } else {
    // Heater-off was not ACKed: the chip may still be conditioning. Never add
    // to that; the first command has to be one that ends it.
    s.sgpCond = SNS_COND_EXIT;
  }
  s.sgpPhase = 0;
  s.sgpAnchor = false;
  s.sgpNext = millis();
  s.sgpFail = 0;
  s.sgpCount = 0;
  s.sgpStale = false;
  snsSgpStartAlgorithms(s);
  return true;
}

static void snsSgpCompensation(const AirSensors& s, uint16_t* args) {
  if (s.shtValid && s.shtSt == SNS_OK) {
    args[0] = snsRhTicks(s.shtRH);
    args[1] = snsTTicks(s.shtT);
  } else if (s.scdValid && s.scdSt == SNS_OK) {
    args[0] = snsRhTicks(s.scdRH);
    args[1] = snsTTicks(s.scdT);
  } else {
    args[0] = 0x8000;  // 50 %RH
    args[1] = 0x6666;  // 25 C
  }
}

// Sends the command of one tick
static void snsSgpSend(AirSensors& s, uint32_t now) {
  if (s.sgpSt == SNS_ERROR && s.sgpCount && !s.sgpStale && (uint32_t)(now - s.sgpLastOkAt) > SNS_SGP_STALE_MS) {
    s.sgpStale = true;
  }
  uint16_t args[2];
  snsSgpCompensation(s, args);

  // May this tick be a conditioning command?
  bool cond = false;
  if (s.sgpMode == 2 && (s.sgpCond == SNS_COND_ARMED || s.sgpCond == SNS_COND_RUNNING)) {
    const bool open = (s.sgpCond == SNS_COND_ARMED) || ((uint32_t)(now - s.sgpCondAt) < SNS_SGP_COND_MS);
    if (open && s.sgpCondLeft > 0) cond = true;
    else s.sgpCond = SNS_COND_EXIT;  // window over, or all conditioning commands used up
  }

  if (s.sgpCond == SNS_COND_EXIT) {
    // The chip may be in conditioning mode: it needs an ACKed measure command
    // (SGP41 command set) or heater-off before anything else. While the 10 s
    // limit is near this is tried even on a bus that is on hold, and repeated
    // quickly instead of with the next 1 Hz tick.
    const bool urgent = (uint32_t)(now - s.sgpCondAt) < SNS_SGP_COND_URGENT_MS;
    bool closed;
    if (s.sgpMode == 2) {
      if (snsCmd16(SNS_ADDR_SGP4X, 0x2619, args, 2, urgent)) {
        s.sgpCond = SNS_COND_DONE;
        s.sgpPhase = 2;
        s.sgpWait = 55;
        s.sgpCmdAt = millis();
        return;
      }
      s.sgpErr++;
      s.sgpFail++;
      closed = snsCmd16(SNS_ADDR_SGP4X, 0x3615, NULL, 0, urgent && !g_snsBus.skip);  // not if 0x2619 just hung
    } else {
      closed = snsCmd16(SNS_ADDR_SGP4X, 0x3615, NULL, 0, urgent);
      if (!closed && urgent) {
        s.sgpErr++;
        s.sgpFail++;
      }
    }
    if (closed) {
      s.sgpCond = SNS_COND_DONE;  // heater off (1 ms): measuring starts with the next tick
      return;
    }
    if (urgent) {
      const bool hung = g_snsBus.skip && g_snsBus.lastMs >= SNS_BUS_LONG_MS;
      s.sgpNext = millis() + (hung ? SNS_SGP_COND_RETRY_SLOW_MS : SNS_SGP_COND_RETRY_MS);
      return;
    }
    if (s.sgpMode == 2) return;
    // SGP40 command set and no answer to heater-off for more than 10 s: go on
    // with the measure command; a chip that answers it is not conditioning.
  }

  uint16_t cmd = 0x260F;  // SGP40 measure_raw_signal
  if (s.sgpMode == 2) cmd = cond ? 0x2612 : 0x2619;  // SGP41 execute_conditioning / measure_raw_signals
  if (cond) {
    if (s.sgpCondLeft == SNS_SGP_COND_CMDS) s.sgpCondAt = now;  // first attempt (used if none is ever ACKed)
    s.sgpCondLeft--;
  }
  if (snsCmd16(SNS_ADDR_SGP4X, cmd, args, 2)) {
    if (cond && s.sgpCond == SNS_COND_ARMED) {
      s.sgpCond = SNS_COND_RUNNING;
      s.sgpCondAt = now;  // the window starts with the first ACKed 0x2612 ('now' was taken before sending)
    }
    s.sgpPhase = (cmd == 0x2619) ? 2 : 1;   // words expected
    s.sgpWait = (cmd == 0x260F) ? 35 : 55;  // 30 ms / 50 ms per Sensirion driver
    s.sgpCmdAt = millis();
  } else {
    s.sgpErr++;
    s.sgpFail++;
  }
}

// Reads the answer to the last command
static void snsSgpRead(AirSensors& s, uint32_t now) {
  const int words = s.sgpPhase;
  s.sgpPhase = 0;
  uint16_t w[2] = {0, 0};
  if (!snsReadWords(SNS_ADDR_SGP4X, w, words)) {
    s.sgpErr++;
    s.sgpFail++;
    return;
  }
  s.sgpFail = 0;
  if (s.sgpCond == SNS_COND_EXIT) s.sgpCond = SNS_COND_DONE;  // SGP40 command set: the chip delivered a measurement
  s.srawVoc = w[0];
  s.srawNox = (words == 2) ? w[1] : 0;  // 0 during conditioning (ignored by the algorithm)
  if (s.sgpStale) {
    snsSgpStartAlgorithms(s);  // Sensirion: do not reuse the state after interruptions of more than 10 minutes
    s.sgpStale = false;
  }
  s.vocIdx = g_snsVoc.process((int32_t)s.srawVoc);
  s.vocSamples++;
  s.vocValid = s.vocIdx > 0;  // 0 = initial blackout (~45 s)
  if (s.sgpMode == 2) {
    s.noxIdx = g_snsNox.process((int32_t)s.srawNox);
    s.noxValid = s.noxIdx > 0;
  }
  s.sgpCount++;
  s.sgpLastOkAt = now;
  s.sgpSt = SNS_OK;
}

// Three failures in a row: error state and, for a chip the feature set did
// not identify and that never delivered a sample, the other command set.
static void snsSgpFailCheck(AirSensors& s) {
  if (s.sgpFail < 3) return;
  s.sgpFail = 0;
  s.sgpSt = SNS_ERROR;
  s.vocValid = s.noxValid = false;
  if (s.sgpIdent || s.sgpCount != 0) return;
  if (s.sgpMode == 2 && (s.sgpCond == SNS_COND_ARMED || s.sgpCond == SNS_COND_RUNNING)) {
    // Leaving the SGP41 command set ends the conditioning for good: heater off
    // now, and no 0x2612 when this command set is tried again.
    if (snsCmd16(SNS_ADDR_SGP4X, 0x3615, NULL, 0, !g_snsBus.skip)) {
      s.sgpCond = SNS_COND_DONE;
    } else {
      s.sgpCond = SNS_COND_EXIT;
      s.sgpNext = millis() + SNS_SGP_COND_RETRY_MS;
    }
  }
  s.sgpMode = (s.sgpMode == 1) ? 2 : 1;
  s.sgp41 = (s.sgpMode == 2);
  if (s.sgpMode == 2 && s.sgpCond == SNS_COND_NONE) {
    s.sgpCond = SNS_COND_ARMED;  // the chip is idle (heater-off was ACKed at init): condition once
    s.sgpCondAt = millis();
  }
  snsSgpStartAlgorithms(s);
}

static void snsSgpPoll(AirSensors& s, uint32_t now) {
  if (s.sgpSt == SNS_ABSENT) return;
  if (s.sgpPhase != 0) {
    if ((int32_t)(now - s.sgpCmdAt) < (int32_t)s.sgpWait) return;
    snsSgpRead(s, now);
    snsSgpFailCheck(s);
    if (g_snsBus.skip) return;  // the read was slow: the command waits for the next call
    now = millis();
  }
  // One command per second on a fixed grid (the gas index algorithm needs a
  // constant 1 s interval). An open conditioning window is closed on time even
  // when the grid has slipped because the caller was blocked for a while.
  const bool onGrid = (int32_t)(now - s.sgpNext) >= 0;
  const bool closeNow = (s.sgpCond == SNS_COND_RUNNING) && ((uint32_t)(now - s.sgpCondAt) >= SNS_SGP_COND_END_MS);
  if (!onGrid && !closeNow) return;
  if (!s.sgpAnchor || !onGrid) {
    s.sgpAnchor = true;
    s.sgpNext = now + 1000;
  } else {
    s.sgpNext += 1000;
    if ((int32_t)(now - s.sgpNext) > 0) s.sgpNext = now + 1000;
  }
  snsSgpSend(s, now);
  snsSgpFailCheck(s);
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------
typedef void (*SnsProgressFn)(const char* msg, float progress);

static void snsBegin(AirSensors& s, SnsProgressFn progress) {
  memset(&s, 0, sizeof(s));
  s.sda = s.scl = -1;
  memset(&g_snsBus, 0, sizeof(g_snsBus));
  if (progress) progress("scanning I2C bus...", 0.25f);
  snsDetectBus(s);
  if (s.sda < 0) {
    if (progress) progress("no sensor answered - check the cable", 0.95f);
  } else {
    if (progress) progress("SHT45  temperature + humidity", 0.4f);
    g_snsBus.skip = false;
    snsShtInit(s);
    if (progress) progress("SCD41  CO2 sensor", 0.55f);
    g_snsBus.skip = false;
    snsScdStart(s);
    while (s.scdBoot) {  // about 565 ms
      delay(1);
      g_snsBus.skip = false;
      snsScdStep(s);
    }
    if (progress) progress("SGP4x  VOC / NOx sensor", 0.85f);
    g_snsBus.skip = false;
    snsSgpInit(s);
    if (progress) progress("ready", 1.0f);
  }
  g_snsBus.skip = false;
  s.busErr = g_snsBus.faults;
  s.rescanNext = millis() + SNS_RESCAN_MS;
}

// Hot-plug: every SNS_RESCAN_MS look for what was not found before.
//  - no bus known: ONE pin pair per tick, round-robin (at most 4 probes, at
//    most one of them can hang). A pair whose probe hung for a long time is
//    left out for 1, then 3 rounds.
//  - bus known: probe the addresses of sensors that are still absent.
static void snsRescan(AirSensors& s, uint32_t now) {
  if ((int32_t)(now - s.rescanNext) < 0) return;
  s.rescanNext = now + SNS_RESCAN_MS;
  if (s.sda < 0) {
    const int i = s.rescanPair;
    s.rescanPair = (uint8_t)((i + 1) % SNS_PIN_PAIRS);
    if (s.pairSkip[i] > 0) {
      s.pairSkip[i]--;
      return;
    }
    const uint32_t faults = g_snsBus.faults;
    const int n = snsTryPair(i);
    const bool longHang = (g_snsBus.faults != faults) && (g_snsBus.lastMs >= SNS_BUS_LONG_MS);
    if (n > 0 && snsAdoptPair(s, i, false)) {
      snsShtInit(s);
      snsScdStart(s);
      snsSgpInit(s);
      return;
    }
    Wire.end();
    if (longHang) {
      s.pairPenalty[i] = s.pairPenalty[i] ? 3 : 1;
      s.pairSkip[i] = s.pairPenalty[i];
    } else {
      s.pairPenalty[i] = 0;
    }
    return;
  }
  if (s.shtSt == SNS_ABSENT && (snsProbe(SNS_ADDR_SHT45) || snsProbe(SNS_ADDR_SHT45_ALT))) snsShtInit(s);
  if (s.sgpSt == SNS_ABSENT && snsProbe(SNS_ADDR_SGP4X)) snsSgpInit(s);
  if (s.scdSt == SNS_ABSENT && !s.scdBoot && snsProbe(SNS_ADDR_SCD41)) snsScdStart(s);
}

// Call often (every loop pass) with now = millis().
//
// Time spent in one call (all frames at 100 kHz):
//  - normal: at most one SHT45 frame (< 1 ms), two SGP4x frames (< 2 ms) and
//    one SCD41 query (two 2 ms waits when a sample is fetched): about 6 ms
//    worst case, a few microseconds in most calls.
//  - a sensor is hot-plugged on the known bus: its init runs once, SHT45 about
//    22 ms, SGP4x about 9 ms; the SCD41 start-up (565 ms) is spread over calls.
//  - no bus known: one pin pair per SNS_RESCAN_MS, 2 ms + four address probes;
//    about 50 ms once in the call that finds sensors (bus scan + init).
//  - bus hangs (a line stuck low): at most ONE transaction per call runs into
//    the timeout of the core: SNS_I2C_TIMEOUT_MS (20 ms, plus up to 50 ms bus
//    recovery inside the driver) with arduino-esp32 3.x / 4.x; with 2.0.x up
//    to 1 s unless the hardware timeout (SNS_I2C_HW_TIMEOUT_EXP) ends it
//    earlier. After hangs of >= 100 ms the bus is left alone for 1, 2, 4, 8 s.
//    The command that ends an SGP41 conditioning window is the only one that
//    is sent while the bus is on hold (one per call, repeated every 100 ms,
//    400 ms after a long hang, until 10.5 s after the window started).
static void snsPoll(AirSensors& s, uint32_t now) {
  g_snsBus.skip = false;
  snsShtPoll(s, now);
  // After a slow transaction the others wait for the next call (their
  // schedules stay due). Fresh time: the part before may have taken a while.
  if (!g_snsBus.skip) snsSgpPoll(s, millis());
  if (!g_snsBus.skip) snsScdPoll(s, millis());
  if (!g_snsBus.skip) snsRescan(s, millis());
  s.busErr = g_snsBus.faults;
}

// Seconds left in the VOC index warm-up: the number of 1 Hz samples the Gas
// Index Algorithm still needs before it returns its first index. 0 when the
// index is valid, when there is no SGP4x, when the SGP4x is in SNS_ERROR
// (nothing is being learned) and once the 45 s blackout has passed.
static int snsVocWarmupLeft(const AirSensors& s) {
  if (s.sgpSt == SNS_ABSENT || s.sgpSt == SNS_ERROR || s.vocValid) return 0;
  int left = SNS_VOC_BLACKOUT_SAMPLES - (int)s.vocSamples;
  return left > 0 ? left : 0;
}
