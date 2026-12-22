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
//           SGP41 conditioning 0x2612 for 10 s (50 ms, 1 word), then
//           measure 0x2619 (50 ms, SRAW_VOC + SRAW_NOX). Arguments: RH ticks
//           (%RH*65535/100) then T ticks ((T+45)*65535/175), each + CRC.
//           Sampled at exactly 1 Hz and fed to Sensirion's Gas Index
//           Algorithm (VOC index 1..500, NOx index 1..500, 0 = warming up).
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
#define SNS_SHT_PERIOD_MS 2000  // SHT45 every 2 s (keeps self-heating negligible)
#endif
#ifndef SNS_AMBIENT_PRESSURE_PA
#define SNS_AMBIENT_PRESSURE_PA 0  // 0 = keep SCD41 default (101300 Pa); else e.g. 95000
#endif

#define SNS_ADDR_SHT45 0x44
#define SNS_ADDR_SHT45_ALT 0x45
#define SNS_ADDR_SGP4X 0x59
#define SNS_ADDR_SCD41 0x62

enum { SNS_ABSENT = 0, SNS_INIT = 1, SNS_OK = 2, SNS_ERROR = 3 };  // == GxSensorState

// I2C pin candidates tried at boot (SDA, SCL).
//  1) T-Display-S3 4-pin JST-SH connector "G 3V 43 44" (Qwiic order: SDA=43, SCL=44)
//  2) same pins swapped (in case a cable crosses SDA/SCL)
//  3) header I2C bus IIC_SDA=18 / IIC_SCL=17 (has 10K pull-ups on the board)
//  4) same pins swapped
static const int8_t kSnsPins[][2] = {{43, 44}, {44, 43}, {18, 17}, {17, 18}};

struct AirSensors {
  // bus
  int sda, scl;
  uint8_t found[16];
  uint8_t foundN;

  // per-sensor state
  uint8_t shtSt, scdSt, sgpSt;
  uint8_t shtAddr;
  bool sgp41;
  uint8_t sgpMode;  // 0 = unknown, 1 = SGP40, 2 = SGP41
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

  // scheduler (internal)
  uint8_t shtPhase, sgpPhase;
  uint32_t shtNext, shtCmdAt, scdNext, sgpNext, sgpCmdAt, rescanNext;
  uint8_t shtFail, scdFail, sgpFail;
  uint8_t sgpCondLeft;
  uint32_t scdStartAt, scdLastData;
};

static VOCGasIndexAlgorithm g_snsVoc;
static NOxGasIndexAlgorithm g_snsNox;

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

static bool snsProbe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

static bool snsCmd8(uint8_t addr, uint8_t cmd) {
  Wire.beginTransmission(addr);
  Wire.write(cmd);
  return Wire.endTransmission() == 0;
}

// 16-bit command followed by n argument words (each with CRC)
static bool snsCmd16(uint8_t addr, uint16_t cmd, const uint16_t* args = NULL, int nArgs = 0) {
  Wire.beginTransmission(addr);
  Wire.write((uint8_t)(cmd >> 8));
  Wire.write((uint8_t)(cmd & 0xFF));
  for (int i = 0; i < nArgs; i++) {
    uint8_t w[2] = {(uint8_t)(args[i] >> 8), (uint8_t)(args[i] & 0xFF)};
    Wire.write(w[0]);
    Wire.write(w[1]);
    Wire.write(snsCrc8(w, 2));
  }
  return Wire.endTransmission() == 0;
}

// Read n words (2 bytes + CRC each). Returns false on short read / CRC error.
static bool snsReadWords(uint8_t addr, uint16_t* out, int n) {
  const size_t len = (size_t)n * 3;
  size_t got = Wire.requestFrom((uint16_t)addr, len, true);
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

// Tries each pin pair and keeps the one where most known sensors answer.
static bool snsDetectBus(AirSensors& s) {
  int best = -1, bestN = 0;
  const int nCand = (int)(sizeof(kSnsPins) / sizeof(kSnsPins[0]));
  for (int i = 0; i < nCand; i++) {
    Wire.end();
    if (!Wire.begin((int)kSnsPins[i][0], (int)kSnsPins[i][1], (uint32_t)SNS_I2C_HZ)) continue;
    delay(2);
    int n = snsCountKnown();
    if (n > bestN) {
      bestN = n;
      best = i;
    }
    if (n == 3) break;  // all three found, stop searching
  }
  Wire.end();
  if (best < 0) {
    s.sda = s.scl = -1;
    s.foundN = 0;
    return false;
  }
  s.sda = kSnsPins[best][0];
  s.scl = kSnsPins[best][1];
  Wire.begin(s.sda, s.scl, (uint32_t)SNS_I2C_HZ);
  delay(2);
  // full scan for the diagnostics page
  s.foundN = 0;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    if (snsProbe(a) && s.foundN < sizeof(s.found)) s.found[s.foundN++] = a;
  }
  return true;
}

// Rebuild the "found on the bus" list. Sensors that are already running are
// listed without probing (a busy SGP4x / SHT45 NACKs while it measures).
static void snsBuildFound(AirSensors& s) {
  s.foundN = 0;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    bool known = (a == s.shtAddr && s.shtSt != SNS_ABSENT) || (a == SNS_ADDR_SGP4X && s.sgpSt != SNS_ABSENT) ||
                 (a == SNS_ADDR_SCD41 && s.scdSt != SNS_ABSENT);
    if ((known || snsProbe(a)) && s.foundN < sizeof(s.found)) s.found[s.foundN++] = a;
  }
}

// ---------------------------------------------------------------------------
// SHT45
// ---------------------------------------------------------------------------
static bool snsShtInit(AirSensors& s) {
  s.shtSt = SNS_ABSENT;
  uint8_t addr = 0;
  if (snsProbe(SNS_ADDR_SHT45)) addr = SNS_ADDR_SHT45;
  else if (snsProbe(SNS_ADDR_SHT45_ALT)) addr = SNS_ADDR_SHT45_ALT;
  if (!addr) return false;
  s.shtAddr = addr;
  s.shtSt = SNS_INIT;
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

static void snsShtPoll(AirSensors& s, uint32_t now) {
  if (s.shtSt == SNS_ABSENT) return;
  if (s.shtPhase == 0) {
    if ((int32_t)(now - s.shtNext) < 0) return;
    s.shtNext += SNS_SHT_PERIOD_MS;
    if ((int32_t)(now - s.shtNext) > 0) s.shtNext = now + SNS_SHT_PERIOD_MS;
    if (snsCmd8(s.shtAddr, 0xFD)) {  // measure T & RH, high precision, no heater
      s.shtCmdAt = now;
      s.shtPhase = 1;
    } else {
      s.shtErr++;
      if (++s.shtFail >= 3) s.shtSt = SNS_ERROR;
    }
    return;
  }
  if (now - s.shtCmdAt < 11) return;  // max conversion time ~8.2 ms, drivers wait 10 ms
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
    s.shtErr++;
    if (++s.shtFail >= 3) {
      s.shtSt = SNS_ERROR;
      s.shtValid = false;
      snsCmd8(s.shtAddr, 0x94);  // try a soft reset
    }
  }
}

// ---------------------------------------------------------------------------
// SCD41
// ---------------------------------------------------------------------------
static bool snsScdInit(AirSensors& s) {
  s.scdSt = SNS_ABSENT;
  s.scdValid = false;
  // a sensor in power-down mode does not ACK its address; wake_up first
  Wire.beginTransmission(SNS_ADDR_SCD41);
  Wire.write(0x36);
  Wire.write(0xF6);
  Wire.endTransmission();  // wake_up: the sensor does not ACK this, ignore
  delay(30);
  if (!snsProbe(SNS_ADDR_SCD41)) return false;
  s.scdSt = SNS_INIT;
  snsCmd16(SNS_ADDR_SCD41, 0x3F86);  // stop periodic measurement (it keeps running across MCU resets)
  delay(500);
  snsCmd16(SNS_ADDR_SCD41, 0x3646);  // reinit (reload settings from EEPROM)
  delay(30);
  uint16_t w[3];
  bool ok = snsCmd16(SNS_ADDR_SCD41, 0x3682);  // serial number
  delay(2);
  if (ok && snsReadWords(SNS_ADDR_SCD41, w, 3)) {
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
  s.scdStartAt = millis();
  s.scdLastData = 0;
  s.scdCount = 0;
  s.scdNext = millis() + 1000;
  s.scdFail = 0;
  return true;
}

static void snsScdPoll(AirSensors& s, uint32_t now) {
  if (s.scdSt == SNS_ABSENT) return;
  if ((int32_t)(now - s.scdNext) < 0) return;
  s.scdNext = now + 1000;  // poll data-ready once a second (new data every 5 s)
  uint16_t w[3];
  bool ok = snsCmd16(SNS_ADDR_SCD41, 0xE4B8);  // get_data_ready_status
  delay(2);
  ok = ok && snsReadWords(SNS_ADDR_SCD41, w, 1);
  if (!ok) {
    s.scdErr++;
    if (++s.scdFail >= 5) {
      s.scdSt = SNS_ERROR;
      s.scdValid = false;
      if (s.scdFail >= 15) {  // ~15 s without answer: restart the sensor
        snsScdInit(s);
      }
    }
    return;
  }
  if ((w[0] & 0x07FF) == 0) {
    // no new data yet (one sample every 5 s); detect a stalled sensor
    uint32_t since = now - (s.scdCount ? s.scdLastData : s.scdStartAt);
    if (since > 30000) {
      s.scdSt = SNS_ERROR;
      s.scdValid = false;
    }
    if (since > 60000) snsScdInit(s);  // restart periodic measurement
    return;
  }
  ok = snsCmd16(SNS_ADDR_SCD41, 0xEC05);  // read_measurement
  delay(2);
  ok = ok && snsReadWords(SNS_ADDR_SCD41, w, 3);
  if (!ok) {
    s.scdErr++;
    ++s.scdFail;
    return;
  }
  s.scdFail = 0;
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
  if (!snsProbe(SNS_ADDR_SGP4X)) return false;
  s.sgpSt = SNS_INIT;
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
  if (s.sgpMode == 0) s.sgpMode = 1;  // unknown: start with the SGP40 command set
  s.sgp41 = (s.sgpMode == 2);
  s.sgpCondLeft = s.sgp41 ? 10 : 0;  // SGP41: <= 10 s NOx conditioning after power-up
  s.sgpPhase = 0;
  s.sgpNext = millis();
  s.sgpFail = 0;
  snsSgpStartAlgorithms(s);
  return true;
}

static void snsSgpCompensation(const AirSensors& s, uint16_t* args) {
  if (s.shtValid) {
    args[0] = snsRhTicks(s.shtRH);
    args[1] = snsTTicks(s.shtT);
  } else if (s.scdValid) {
    args[0] = snsRhTicks(s.scdRH);
    args[1] = snsTTicks(s.scdT);
  } else {
    args[0] = 0x8000;  // 50 %RH
    args[1] = 0x6666;  // 25 C
  }
}

static void snsSgpPoll(AirSensors& s, uint32_t now) {
  if (s.sgpSt == SNS_ABSENT) return;
  if (s.sgpPhase == 0) {
    if ((int32_t)(now - s.sgpNext) < 0) return;
    s.sgpNext += 1000;  // the gas index algorithm needs a constant 1 s interval
    if ((int32_t)(now - s.sgpNext) > 0) s.sgpNext = now + 1000;
    uint16_t args[2];
    snsSgpCompensation(s, args);
    uint16_t cmd;
    if (s.sgpMode == 2) {
      if (s.sgpCondLeft > 0) {
        cmd = 0x2612;  // execute_conditioning
      } else {
        cmd = 0x2619;  // measure_raw_signals
      }
    } else {
      cmd = 0x260F;  // SGP40 measure_raw_signal
    }
    if (snsCmd16(SNS_ADDR_SGP4X, cmd, args, 2)) {
      s.sgpCmdAt = now;
      s.sgpPhase = (cmd == 0x2619) ? 2 : 1;  // 2 = two words expected
    } else {
      s.sgpErr++;
      s.sgpFail++;
    }
  } else {
    uint32_t wait = (s.sgpMode == 2) ? 55 : 35;  // 50 ms / 30 ms per Sensirion driver
    if (now - s.sgpCmdAt < wait) return;
    int words = s.sgpPhase;
    s.sgpPhase = 0;
    uint16_t w[2] = {0, 0};
    if (snsReadWords(SNS_ADDR_SGP4X, w, words)) {
      s.sgpFail = 0;
      s.srawVoc = w[0];
      s.srawNox = (words == 2) ? w[1] : 0;  // 0 during conditioning (ignored by the algorithm)
      if (s.sgpMode == 2 && s.sgpCondLeft > 0) s.sgpCondLeft--;
      s.vocIdx = g_snsVoc.process((int32_t)s.srawVoc);
      s.vocSamples++;
      s.vocValid = s.vocIdx > 0;  // 0 = initial blackout (~45 s)
      if (s.sgpMode == 2) {
        s.noxIdx = g_snsNox.process((int32_t)s.srawNox);
        s.noxValid = s.noxIdx > 0;
      }
      s.sgpCount++;
      s.sgpSt = SNS_OK;
    } else {
      s.sgpErr++;
      s.sgpFail++;
    }
  }
  if (s.sgpFail >= 3) {
    s.sgpFail = 0;
    s.sgpSt = SNS_ERROR;
    s.vocValid = s.noxValid = false;
    if (s.sgpCount == 0) {
      // never worked: the chip did not accept this command set, try the other one
      s.sgpMode = (s.sgpMode == 1) ? 2 : 1;
      s.sgp41 = (s.sgpMode == 2);
      s.sgpCondLeft = s.sgp41 ? 10 : 0;
      snsSgpStartAlgorithms(s);
    }
  }
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------
typedef void (*SnsProgressFn)(const char* msg, float progress);

static void snsBegin(AirSensors& s, SnsProgressFn progress) {
  memset(&s, 0, sizeof(s));
  s.sda = s.scl = -1;
  if (progress) progress("scanning I2C bus...", 0.25f);
  snsDetectBus(s);
  if (s.sda < 0) {
    if (progress) progress("no sensor answered - check the cable", 0.95f);
  } else {
    if (progress) progress("SHT45  temperature + humidity", 0.4f);
    snsShtInit(s);
    if (progress) progress("SCD41  CO2 sensor", 0.55f);
    snsScdInit(s);
    if (progress) progress("SGP4x  VOC / NOx sensor", 0.85f);
    snsSgpInit(s);
    if (progress) progress("ready", 1.0f);
  }
  s.rescanNext = millis() + 10000;
}

// Re-detect sensors that were not found (hot-plug) every 10 s
static void snsRescan(AirSensors& s, uint32_t now) {
  if ((int32_t)(now - s.rescanNext) < 0) return;
  s.rescanNext = now + 10000;
  if (s.sda < 0) {
    if (snsDetectBus(s)) {
      snsShtInit(s);
      snsScdInit(s);
      snsSgpInit(s);
    }
    return;
  }
  bool changed = false;
  if (s.shtSt == SNS_ABSENT && (snsProbe(SNS_ADDR_SHT45) || snsProbe(SNS_ADDR_SHT45_ALT))) changed |= snsShtInit(s);
  if (s.sgpSt == SNS_ABSENT && snsProbe(SNS_ADDR_SGP4X)) changed |= snsSgpInit(s);
  if (s.scdSt == SNS_ABSENT && snsProbe(SNS_ADDR_SCD41)) changed |= snsScdInit(s);
  if (changed) snsBuildFound(s);
}

static void snsPoll(AirSensors& s, uint32_t now) {
  snsShtPoll(s, now);
  snsSgpPoll(s, now);
  snsScdPoll(s, now);
  snsRescan(s, now);
}

// Seconds left in the VOC index warm-up (0 when done or no SGP)
static int snsVocWarmupLeft(const AirSensors& s) {
  if (s.sgpSt == SNS_ABSENT || s.vocValid) return 0;
  int left = 46 - (int)s.vocSamples;  // Gas Index Algorithm: 45 s initial blackout at 1 Hz
  return left > 0 ? left : 1;
}
