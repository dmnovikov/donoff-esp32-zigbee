// I2C sensors found at start: ADS1115 (NTC thermistors), BMP280 (pressure, temperature), BH1750 (light).
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// i2cPresent: a device acknowledges its address.
static bool i2cPresent(uint8_t a) {
  Wire.beginTransmission(a);
  return Wire.endTransmission() == 0;
}

static bool i2cWrite(uint8_t a, const uint8_t *b, size_t n) {
  Wire.beginTransmission(a);
  Wire.write(b, n);
  return Wire.endTransmission() == 0;
}

static bool i2cRead(uint8_t a, uint8_t reg, uint8_t *b, size_t n) {
  Wire.beginTransmission(a);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(a, (uint8_t)n) != n) return false;
  for (size_t i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}

// ---- ADS1115: 4 single-ended inputs, an NTC in a divider on each ----
// The NTC parameters: 10k at 25 C, B 3950, a 10k resistor from 3.3 V, the NTC to GND.
struct Ntc {
  float r25 = 10000, beta = 3950, rFixed = 10000, vcc = 3.3f;
};

class Ads1115 {
 public:
  uint8_t addr = 0;
  Ntc ntc;

  // find: the first ADS1115 at 0x48..0x4B. Its config register keeps the last value written while the
  // chip has power (after a restart of this board it holds our own last conversion), so write the
  // reset value 0x8583 and read it back (the OS bit reads 1 when idle).
  bool find() {
    for (uint8_t a = 0x48; a <= 0x4B; a++) {
      if (!i2cPresent(a)) continue;
      uint8_t w[3] = {0x01, 0x85, 0x83}, b[2];
      if (i2cWrite(a, w, 3) && i2cRead(a, 0x01, b, 2) && (((b[0] << 8) | b[1]) & 0x7fff) == 0x0583) {
        addr = a;
        return true;
      }
    }
    return false;
  }

  // volts of input ch (0..3), single shot, +-4.096 V, 128 SPS. NAN on an error.
  float volts(int ch) {
    uint16_t cfg = 0x8000 | ((4 + ch) << 12) | (1 << 9) | (1 << 8) | (4 << 5) | 3;
    uint8_t w[3] = {0x01, (uint8_t)(cfg >> 8), (uint8_t)cfg};
    if (!i2cWrite(addr, w, 3)) return NAN;
    // wait for the end of the conversion (OS bit back to 1), not a fixed time: read too early, the
    // result register still holds the previous input
    uint8_t b[2];
    uint32_t t0 = millis();
    do {
      delay(2);
      if (!i2cRead(addr, 0x01, b, 2)) return NAN;
      if (millis() - t0 > 100) return NAN;
    } while (!(b[0] & 0x80));
    if (!i2cRead(addr, 0x00, b, 2)) return NAN;
    return (int16_t)((b[0] << 8) | b[1]) * 4.096f / 32768.0f;
  }

  // temperature of the NTC on ch; false if the input is open or shorted.
  bool temp(int ch, float *t) {
    float v = volts(ch);
    if (isnan(v) || v > ntc.vcc * 0.98f || v < ntc.vcc * 0.02f) return false;
    float r = ntc.rFixed * v / (ntc.vcc - v);
    *t = 1.0f / (1.0f / 298.15f + logf(r / ntc.r25) / ntc.beta) - 273.15f;
    return *t > -55 && *t < 150;
  }
};

// ---- BMP280 ----
class Bmp280 {
 public:
  uint8_t addr = 0, chipId = 0;

  bool find() {
    for (uint8_t a : {0x76, 0x77}) {
      uint8_t id = 0;
      // 0x58 BMP280; 0x60 BME280 (often sold as a BMP280): the same temperature and pressure
      if (i2cPresent(a) && i2cRead(a, 0xD0, &id, 1) && (id == 0x58 || id == 0x60)) {
        chipId = id;
        addr = a;
        return init();
      }
    }
    return false;
  }

  bool hasHumidity() const { return chipId == 0x60; }

  // read: temperature (C), pressure (hPa) and, a BME280 only, relative humidity (%; NAN otherwise).
  bool read(float *t, float *p, float *h = nullptr) {
    uint8_t b[8];
    if (h) *h = NAN;
    if (!i2cRead(addr, 0xF7, b, hasHumidity() ? 8 : 6)) return false;
    int32_t adcP = (b[0] << 12) | (b[1] << 4) | (b[2] >> 4);
    int32_t adcT = (b[3] << 12) | (b[4] << 4) | (b[5] >> 4);
    if (adcT == 0x80000) return false;  // no measurement yet
    double v1 = (adcT / 16384.0 - T1 / 1024.0) * T2;
    double v2 = (adcT / 131072.0 - T1 / 8192.0) * (adcT / 131072.0 - T1 / 8192.0) * T3;
    double fine = v1 + v2;
    *t = fine / 5120.0;
    v1 = fine / 2.0 - 64000.0;
    v2 = v1 * v1 * P6 / 32768.0 + v1 * P5 * 2.0;
    v2 = v2 / 4.0 + P4 * 65536.0;
    v1 = (P3 * v1 * v1 / 524288.0 + P2 * v1) / 524288.0;
    v1 = (1.0 + v1 / 32768.0) * P1;
    if (v1 == 0) return false;
    double pr = 1048576.0 - adcP;
    pr = (pr - v2 / 4096.0) * 6250.0 / v1;
    v1 = P9 * pr * pr / 2147483648.0;
    v2 = pr * P8 / 32768.0;
    *p = (pr + (v1 + v2 + P7) / 16.0) / 100.0;
    if (h && hasHumidity()) {
      int32_t adcH = (b[6] << 8) | b[7];
      if (adcH != 0x8000) {  // 0x8000: humidity skipped
        double x = fine - 76800.0;
        x = (adcH - (H4 * 64.0 + H5 / 16384.0 * x)) *
            (H2 / 65536.0 * (1.0 + H6 / 67108864.0 * x * (1.0 + H3 / 67108864.0 * x)));
        x = x * (1.0 - H1 * x / 524288.0);
        *h = x < 0 ? 0 : x > 100 ? 100 : x;
      }
    }
    return true;
  }

 private:
  uint16_t T1, P1;
  int16_t T2, T3, P2, P3, P4, P5, P6, P7, P8, P9;
  uint8_t H1 = 0, H3 = 0;  // BME280 humidity
  int16_t H2 = 0, H4 = 0, H5 = 0;
  int8_t H6 = 0;

  bool init() {
    uint8_t c[24];
    if (!i2cRead(addr, 0x88, c, 24)) return false;
    auto u = [&](int i) { return (uint16_t)(c[i] | (c[i + 1] << 8)); };
    T1 = u(0), T2 = u(2), T3 = u(4);
    P1 = u(6), P2 = u(8), P3 = u(10), P4 = u(12), P5 = u(14), P6 = u(16), P7 = u(18), P8 = u(20), P9 = u(22);
    if (hasHumidity()) {
      uint8_t h[7];
      if (!i2cRead(addr, 0xA1, &H1, 1) || !i2cRead(addr, 0xE1, h, 7)) return false;
      H2 = (int16_t)(h[0] | (h[1] << 8));
      H3 = h[2];
      H4 = (int16_t)((int8_t)h[3] * 16 | (h[4] & 0x0F));
      H5 = (int16_t)((int8_t)h[5] * 16 | (h[4] >> 4));
      H6 = (int8_t)h[6];
      uint8_t hum[2] = {0xF2, 0x01};  // humidity x1; takes effect with the write of 0xF4 below
      if (!i2cWrite(addr, hum, 2)) return false;
    }
    uint8_t cfg[2] = {0xF5, 0xA8};   // standby 1 s, filter x4
    uint8_t meas[2] = {0xF4, 0x57};  // temperature x2, pressure x16, normal mode
    return i2cWrite(addr, cfg, 2) && i2cWrite(addr, meas, 2);
  }
};

// ---- BH1750 ----
class Bh1750 {
 public:
  uint8_t addr = 0;

  bool find() {
    for (uint8_t a : {0x23, 0x5C}) {
      uint8_t on = 0x01, cont = 0x10;  // power on, continuous high resolution
      if (i2cPresent(a) && i2cWrite(a, &on, 1) && i2cWrite(a, &cont, 1)) {
        addr = a;
        return true;
      }
    }
    return false;
  }

  bool read(float *lx) {
    if (Wire.requestFrom(addr, (uint8_t)2) != 2) return false;
    uint16_t raw = (Wire.read() << 8) | Wire.read();
    *lx = raw / 1.2f;
    return true;
  }
};
