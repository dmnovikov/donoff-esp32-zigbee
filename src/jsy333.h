// JSY-MK-333 three-phase meter on ESP32-H2: Modbus RTU and the Zigbee endpoint.
// The meter: unit 1, 9600 8N1, UART RX GPIO4 / TX GPIO5, holding registers from 0x0100 (fn 3).
// Register map: the JSY-MK-333 manual and the MycilaJSY library (32-bit values: high word first).
//   0x0100..0x0102 U A/B/C, 0.01 V     0x0103..0x0105 I A/B/C, 0.01 A
//   0x0106..0x0108 P A/B/C, W          0x0109:0x010A total P, W
//   0x0115 frequency, 0.01 Hz          0x0116..0x0119 power factor A/B/C/total, 0.001
//   0x011A.. energy A/B/C, 0x0120:0x0121 total energy, 0.01 kWh
//   0x0132 signs: bit 0..2 P A/B/C negative, bit 3 total P negative
// Zigbee, endpoint 1: Electrical Measurement (per phase rms voltage/current, active power, power factor;
// frequency, total active power) and Metering (current summation delivered, 0.01 kWh).
#pragma once
#include "ZigbeeEP.h"
#include "ezbee/zha.h"
#include "ezbee/zcl/cluster/electrical_measurement_desc.h"
#include "ezbee/zcl/cluster/metering_desc.h"
#include "zbreport.h"

struct Jsy333Data {
  float u[3], i[3], pf[3], pft, f, e;  // V, A, 0..1, Hz, kWh
  int32_t p[3], pt;                    // W
};

class Jsy333 {
public:
  static const uint8_t UNIT = 1;
  void begin(int rx, int tx) { Serial1.begin(9600, SERIAL_8N1, rx, tx); }
  // find: the meter answers a read of 0x0100 (three tries)
  bool find() {
    uint16_t r;
    for (int k = 0; k < 3; k++) {
      if (readRegs(0x0100, 1, &r)) return true;
      delay(200);
    }
    return false;
  }
  bool read(Jsy333Data *d) {
    uint16_t r[0x34];  // 0x0100..0x0133
    if (!readRegs(0x0100, 0x34, r)) return false;
    uint16_t sg = r[0x32];
    for (int k = 0; k < 3; k++) {
      d->u[k] = r[k] / 100.0f;
      d->i[k] = r[3 + k] / 100.0f;
      d->p[k] = (sg & (1 << k)) ? -(int32_t)r[6 + k] : r[6 + k];
      d->pf[k] = r[0x16 + k] / 1000.0f;
    }
    uint32_t pt = (uint32_t)r[9] << 16 | r[10];
    d->pt = (sg & 8) ? -(int32_t)pt : (int32_t)pt;
    d->f = r[0x15] / 100.0f;
    d->pft = r[0x19] / 1000.0f;
    d->e = ((uint32_t)r[0x20] << 16 | r[0x21]) / 100.0f;
    return true;
  }

private:
  static uint16_t crc16(const uint8_t *p, size_t n) {
    uint16_t c = 0xFFFF;
    while (n--) {
      c ^= *p++;
      for (int k = 0; k < 8; k++) c = (c & 1) ? (c >> 1) ^ 0xA001 : c >> 1;
    }
    return c;
  }
  bool readRegs(uint16_t addr, uint8_t n, uint16_t *out) {
    uint8_t q[8] = {UNIT, 3, (uint8_t)(addr >> 8), (uint8_t)addr, 0, n};
    uint16_t c = crc16(q, 6);
    q[6] = c & 0xFF;
    q[7] = c >> 8;
    while (Serial1.available()) Serial1.read();
    Serial1.write(q, 8);
    Serial1.flush();
    uint8_t r[5 + 2 * 0x34 + 8];
    size_t len = 0, want = 5 + 2 * n;
    uint32_t t0 = millis(), last = t0;
    while (millis() - t0 < 1000 && len < sizeof r) {
      if (Serial1.available()) {
        r[len++] = Serial1.read();
        last = millis();
      } else if (len && millis() - last > 20) {
        break;
      } else {
        delay(1);
      }
    }
    size_t s = (len >= 8 && memcmp(r, q, 8) == 0) ? 8 : 0;  // the echo of a half-duplex adapter
    const uint8_t *a = r + s;
    if (len - s < want || a[0] != UNIT || a[1] != 3 || a[2] != 2 * n) return false;
    if (crc16(a, want - 2) != (uint16_t)(a[want - 2] | a[want - 1] << 8)) return false;
    for (int k = 0; k < n; k++) out[k] = a[3 + 2 * k] << 8 | a[4 + 2 * k];
    return true;
  }
};

class ZigbeeJsy333 : public ZigbeeEP {
public:
  // the attributes, in the order of the values of Jsy333Data
  enum { U_A, U_B, U_C, I_A, I_B, I_C, P_A, P_B, P_C, PF_A, PF_B, PF_C, FREQ, P_TOTAL, ENERGY, N_ATTR };

  explicit ZigbeeJsy333(uint8_t endpoint) : ZigbeeEP(endpoint) {
    _device_id = EZB_ZHA_METER_INTERFACE_DEVICE_ID;
    _ep_config = {.ep_id = _endpoint, .app_profile_id = EZB_AF_HA_PROFILE_ID, .app_device_id = EZB_ZHA_METER_INTERFACE_DEVICE_ID, .app_device_version = 0, .reserved = 0};
    _ep_desc = ezb_af_create_endpoint_desc(&_ep_config);
    ezb_af_endpoint_add_cluster_desc(_ep_desc, ezb_zcl_basic_create_cluster_desc(nullptr, EZB_ZCL_CLUSTER_SERVER));
    ezb_af_endpoint_add_cluster_desc(_ep_desc, ezb_zcl_identify_create_cluster_desc(nullptr, EZB_ZCL_CLUSTER_SERVER));

    ezb_zcl_electrical_measurement_cluster_server_config_t ec = {
        .measurement_type = EZB_ZCL_ELECTRICAL_MEASUREMENT_MEASUREMENT_TYPE_ACTIVE_MEASUREMENT_AC |
                            EZB_ZCL_ELECTRICAL_MEASUREMENT_MEASUREMENT_TYPE_PHASE_A_MEASUREMENT |
                            EZB_ZCL_ELECTRICAL_MEASUREMENT_MEASUREMENT_TYPE_PHASE_B_MEASUREMENT |
                            EZB_ZCL_ELECTRICAL_MEASUREMENT_MEASUREMENT_TYPE_PHASE_C_MEASUREMENT};
    ezb_zcl_cluster_desc_t e = ezb_zcl_electrical_measurement_create_cluster_desc(&ec, EZB_ZCL_CLUSTER_SERVER);
    uint16_t u16 = 0, one = 1, hundred = 100;
    int16_t i16 = 0;
    int8_t i8 = 0;
    int32_t i32 = 0;
    for (int k = 0; k < ENERGY; k++) {
      const void *v = k <= I_C || k == FREQ ? (const void *)&u16 : k <= P_C ? (const void *)&i16 : k <= PF_C ? (const void *)&i8 : (const void *)&i32;
      ezb_zcl_electrical_measurement_cluster_desc_add_attr(e, ATTR[k], v);
    }
    // the scales: V and A in 0.01, W in 1, Hz in 0.01
    static const uint16_t mul[] = {0x0600, 0x0602, 0x0604, 0x0400}, div[] = {0x0601, 0x0603, 0x0605, 0x0401};
    for (int k = 0; k < 4; k++) {
      ezb_zcl_electrical_measurement_cluster_desc_add_attr(e, mul[k], &one);
      ezb_zcl_electrical_measurement_cluster_desc_add_attr(e, div[k], k == 2 ? &one : &hundred);
    }
    ezb_af_endpoint_add_cluster_desc(_ep_desc, e);

    ezb_zcl_metering_cluster_server_config_t mc = {.current_summation_delivered = 0, .status = 0, .unit_of_measure = 0 /* kWh */,
                                                   .summation_formatting = 0x2A /* 5 digits . 2 */, .metering_device_type = 0 /* electric */};
    ezb_zcl_cluster_desc_t m = ezb_zcl_metering_create_cluster_desc(&mc, EZB_ZCL_CLUSTER_SERVER);
    uint32_t mmul = 1, mdiv = 100;  // uint24
    ezb_zcl_metering_cluster_desc_add_attr(m, EZB_ZCL_ATTR_METERING_MULTIPLIER_ID, &mmul);
    ezb_zcl_metering_cluster_desc_add_attr(m, EZB_ZCL_ATTR_METERING_DIVISOR_ID, &mdiv);
    ezb_af_endpoint_add_cluster_desc(_ep_desc, m);

    for (int k = 0; k < N_ATTR; k++) {
      ezb_zcl_attr_desc_t d = getEpClusterAttrDesc(cluster(k), EZB_ZCL_CLUSTER_SERVER, ATTR[k]);
      if (d) ezb_zcl_attr_desc_set_access(d, (ezb_zcl_attr_access_t)(ezb_zcl_attr_desc_get_access(d) | EZB_ZCL_ATTR_ACCESS_REPORTING));
    }
  }

  // set: the values into the attributes; the value of each, for the "changed" test of the caller
  void set(const Jsy333Data &d, float out[N_ATTR]) {
    for (int k = 0; k < 3; k++) {
      uint16_t u = (uint16_t)lroundf(d.u[k] * 100), i = (uint16_t)lroundf(d.i[k] * 100);
      int16_t p = (int16_t)constrain(d.p[k], -32767, 32767);
      int8_t pf = (int8_t)lroundf(d.pf[k] * 100);
      put(U_A + k, &u), put(I_A + k, &i), put(P_A + k, &p), put(PF_A + k, &pf);
      out[U_A + k] = d.u[k], out[I_A + k] = d.i[k], out[P_A + k] = d.p[k], out[PF_A + k] = d.pf[k];
    }
    uint16_t f = (uint16_t)lroundf(d.f * 100);
    int32_t pt = d.pt;
    uint64_t e = (uint64_t)llroundf(d.e * 100);
    put(FREQ, &f), put(P_TOTAL, &pt), put(ENERGY, &e);
    out[FREQ] = d.f, out[P_TOTAL] = d.pt, out[ENERGY] = d.e;
  }
  bool report(int k) { return zbReport(_endpoint, cluster(k), ATTR[k]); }

private:
  static constexpr uint16_t ATTR[N_ATTR] = {0x0505, 0x0905, 0x0A05, 0x0508, 0x0908, 0x0A08, 0x050B, 0x090B, 0x0A0B,
                                            0x0510, 0x0910, 0x0A10, 0x0300, 0x0304, 0x0000};
  static uint16_t cluster(int k) { return k == ENERGY ? EZB_ZCL_CLUSTER_ID_METERING : EZB_ZCL_CLUSTER_ID_ELECTRICAL_MEASUREMENT; }
  void put(int k, void *v) { setClusterAttribute(cluster(k), EZB_ZCL_CLUSTER_SERVER, ATTR[k], v, false); }
};
