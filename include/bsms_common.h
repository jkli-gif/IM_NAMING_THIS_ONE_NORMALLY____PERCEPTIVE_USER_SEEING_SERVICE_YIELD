#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <vl53l8cx.h>

// ---------- shared defaults (live values are g_i2cHz / g_rangingHz, changed from the web page) ----------
static const uint8_t  ESPNOW_CH      = 1;
static const uint8_t  PKT_MAGIC     = 0xC7;     // frame packet  node -> main
static const uint8_t  CFG_MAGIC     = 0xC8;     // config packet main -> node
static const uint32_t DEF_I2C_HZ     = 400000;
static const uint8_t  DEF_RANGING_HZ = 10;      // 8x8 mode max = 15
static const bool     STATUS_FILTER  = true;    // only target_status 5/9 count as valid

struct __attribute__((packed)) FramePkt {
  uint8_t magic;
  uint8_t sensorId;     // 2 or 3 (from node)
  int16_t dist[64];     // mm, -1 = no target
};
struct __attribute__((packed)) CfgPkt {
  uint8_t  magic;
  uint32_t i2cHz;
  uint8_t  rangingHz;
};

// ---------- state ----------
static bool     g_tofOk[4]   = {false, false, false, false};
static uint32_t g_tofErrs    = 0;
static uint8_t  g_tofLastErr = 0;
static uint32_t g_i2cHz      = DEF_I2C_HZ;
static uint8_t  g_rangingHz  = DEF_RANGING_HZ;

static uint32_t clampI2c(uint32_t hz) { return hz < 50000 ? 50000 : (hz > 1000000 ? 1000000 : hz); }
static uint8_t  clampHz(int hz)       { return hz < 1 ? 1 : (hz > 15 ? 15 : hz); }

// ---------- persistent hw settings (used by the node; main stores everything in its own param table) ----------
static void cfgLoadHw() {
  Preferences p; p.begin("bsms", false);
  g_i2cHz     = clampI2c(p.getUInt("i2c", DEF_I2C_HZ));
  g_rangingHz = clampHz(p.getUChar("hz", DEF_RANGING_HZ));
  p.end();
}
static void cfgSaveHw() {
  Preferences p; p.begin("bsms", false);
  p.putUInt("i2c", g_i2cHz);
  p.putUChar("hz", g_rangingHz);
  p.end();
}

static void tofSetBusSpeed(uint32_t hz) {
  g_i2cHz = clampI2c(hz);
  Wire.setClock(g_i2cHz);
}
static void tofSetRate(VL53L8CX *s, int n, uint8_t hz) {
  g_rangingHz = clampHz(hz);
  for (int i = 0; i < n; i++) {
    if (!g_tofOk[i]) continue;
    s[i].stop_ranging();
    s[i].set_ranging_frequency_hz(g_rangingHz);
    s[i].start_ranging();
  }
}

// ---------- reading ----------
// out[64] in mm or -1. Returns true if a new frame arrived.
static bool tofRead(VL53L8CX &s, int16_t *out) {
  uint8_t ready = 0;
  uint8_t e = s.check_data_ready(&ready);
  if (e != 0) { g_tofErrs++; g_tofLastErr = e; return false; }
  if (!ready) return false;
  static VL53L8CX_ResultsData r;
  e = s.get_ranging_data(&r);
  if (e != 0) { g_tofErrs++; g_tofLastErr = e; return false; }
  for (uint8_t z = 0; z < 64; z++) {
    int k = VL53L8CX_NB_TARGET_PER_ZONE * z;
    bool ok = r.nb_target_detected[z] > 0;
    uint8_t st = r.target_status[k];
    if (STATUS_FILTER && !(st == 5 || st == 9)) ok = false;
    out[z] = ok ? (int16_t)r.distance_mm[k] : -1;
  }
  return true;
}

// ---------- bring-up ----------
template <typename T>
static auto setPlatformAddr(T &s, uint8_t a, int) -> decltype(s.set_platform_address(a), void()) {
  s.set_platform_address(a);
}
template <typename T>
static void setPlatformAddr(T &, uint8_t, long) {}

typedef void (*TofResultCb)(int idx, bool ok);

static bool probe(uint8_t a7) {
  Wire.beginTransmission(a7);
  return Wire.endTransmission() == 0;
}

// which of the default address and the assigned addresses currently answer
static void busReport(const char *tag, const uint8_t *a7, int n) {
  Serial.printf("  [bus %s] 0x29=%d", tag, (int)probe(0x29));
  for (int i = 0; i < n; i++) Serial.printf(" 0x%02X=%d", a7[i], (int)probe(a7[i]));
  Serial.println();
}

// All LPn must be low beforehand. Per sensor: LPn low->high, init, new address, probe. Up to 3 attempts.
// reverse=true configures the LAST sensor first. Use it when a sensor's LPn doesn't disable it:
// that sensor is always on at 0x29 after power-up, so it must get its own address while the
// others are still held in reset by their working LPn pins.
static int tofBringUp(VL53L8CX *s, int n, const int *lpn, const uint8_t *a8,
                      const uint8_t *a7, TofResultCb cb = nullptr, bool reverse = false) {
  bool ok[4] = {false};
  int good = 0;
  for (int k = 0; k < n; k++) {
    int i = reverse ? (n - 1 - k) : k;
    for (int attempt = 1; attempt <= 3 && !ok[i]; attempt++) {
      digitalWrite(lpn[i], LOW);
      delay(100);
      digitalWrite(lpn[i], HIGH);
      delay(100 + attempt * 100);

      bool at29    = probe(0x29);
      bool atNew   = probe(a7[i]);
      bool rescued = !at29 && atNew;            // kept its address from the previous run

      setPlatformAddr(s[i], 0x52, 0);
      if (rescued) s[i].set_i2c_address(a8[i]); // only re-points the library handle, status ignored

      uint8_t stInit = s[i].init();
      uint8_t stAddr = 255;
      if (stInit == 0) stAddr = rescued ? 0 : s[i].set_i2c_address(a8[i]);
      delay(20);
      bool found = false;
      for (int j = 0; j < 3 && !found; j++) { found = probe(a7[i]); if (!found) delay(20); }

      Serial.printf("sensor %d try %d: at0x29=%s atNew=%s rescue=%s init=%d setaddr=%d probe(0x%02X)=%s\n",
                    i, attempt, at29 ? "yes" : "no", atNew ? "yes" : "no", rescued ? "yes" : "no",
                    stInit, stAddr, a7[i], found ? "OK" : "NOT FOUND");
      ok[i] = (stInit == 0 && stAddr == 0 && found);
    }
    g_tofOk[i] = ok[i];
    if (ok[i]) good++;
    char tag[24]; snprintf(tag, sizeof tag, "after sensor %d", i);
    busReport(tag, a7, n);
    if (cb) cb(i, ok[i]);
  }

  // start ranging, reporting the bus after every step so a brown-out/reset can be pinned to one call
  for (int i = 0; i < n; i++) {
    if (!ok[i]) continue;
    char tag[32];
    s[i].set_resolution(VL53L8CX_RESOLUTION_8X8);
    snprintf(tag, sizeof tag, "s%d set_resolution", i); busReport(tag, a7, n);
    s[i].set_ranging_frequency_hz(g_rangingHz);
    snprintf(tag, sizeof tag, "s%d set_freq", i); busReport(tag, a7, n);
    uint8_t st = s[i].start_ranging();
    Serial.printf("  start_ranging(%d) -> %d\n", i, (int)st);
    snprintf(tag, sizeof tag, "s%d start_ranging", i); busReport(tag, a7, n);
  }
  busReport("final", a7, n);
  return good;
}

// Full re-init (e.g. after lowering the I2C speed): all LPn low first, then normal bring-up.
static int tofReinit(VL53L8CX *s, int n, const int *lpn, const uint8_t *a8,
                     const uint8_t *a7, TofResultCb cb = nullptr, bool reverse = false) {
  for (int i = 0; i < n; i++) { digitalWrite(lpn[i], LOW); g_tofOk[i] = false; }
  delay(50);
  return tofBringUp(s, n, lpn, a8, a7, cb, reverse);
}