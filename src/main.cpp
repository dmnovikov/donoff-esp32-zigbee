// lab240 Zigbee sensor board on ESP32-H2 / ESP32-C6: one firmware, the sensors found at start, and a
// thermostat that follows any of them.
//
// Found at start:
//   DS18B20 on 1-Wire GPIO1 (up to 4)   endpoints 10..13  temperature
//   ADS1115 on I2C, 4 NTC thermistors   endpoints 20..23  temperature
//   BMP280 on I2C                       endpoint 30 temperature, 31 pressure
//   BH1750 on I2C                       endpoint 40       illuminance
//   MAX6675 thermocouple (software SPI) endpoint 50       temperature (open: -127)
//   JSY-MK-333 on UART GPIO4 RX/GPIO5 TX endpoint 1       three-phase meter (see jsy333.h)
// A JSY-MK-333 makes the device a meter, donoff-zjsy333, and nothing else is published. Otherwise the
// model is donoff-zsens whatever is connected: the name in donoff stays, the sensors follow what is found
// (nothing found: one DS18B20 endpoint 10, so the device has an endpoint all the same).
// zigbee2mqtt learns the model and the endpoints at the interview; the z2m-donoff bridge asks for
// one again when the device announces itself: it does at every start (a router back in its network
// sends no announcement by itself).
//
// Pins (H2): GPIO1 1-Wire (4.7k to 3.3 V), GPIO12 SDA, GPIO22 SCL, GPIO10 relay (high = on),
// GPIO9 BOOT button: hold 5 s -> leave the network. C6: see below.
//
// The thermostat (donoff-zsens, endpoint 1, see thermostat.h): setpoint, mode off/heat, running state,
// hysteresis (heat on at setpoint - h, off at setpoint + h) and the sensor it follows (the endpoint of
// one of the sensors above; 0 = the first one found: DS18B20, else NTC1, else BMP/BME280). The relay heats;
// the regulation runs here, so it goes on without the network. Setpoint, mode, hysteresis and sensor are
// kept in flash. No temperature (the sensor lost twice in a row, an NTC open or shorted): the relay is off.
#include <Arduino.h>
#include <Wire.h>
#include "Zigbee.h"
#include "onewire.h"
#include "i2cdev.h"
#include "ezbee/zdo/zdo_dev_srv_disc.h"
#include "jsy333.h"
#include "max6675.h"
#include <Preferences.h>
#include "thermostat.h"

#if CONFIG_IDF_TARGET_ESP32C6
// ESP32-C6: GPIO12/13 are USB, so I2C goes to GPIO3 SDA / GPIO2 SCL; the relay is on GPIO14, the pin where the H2 board
// has GPIO10; the rest as on the H2.
static const int PIN_1WIRE = 1, PIN_SDA = 3, PIN_SCL = 2, PIN_RELAY = 14, PIN_BUTTON = 9, PIN_JSY_RX = 4, PIN_JSY_TX = 5;
static const int PIN_TC_SCK = 6, PIN_TC_SO = 7, PIN_TC_CS = 0;  // MAX6675
#else
static const int PIN_1WIRE = 1, PIN_SDA = 12, PIN_SCL = 22, PIN_RELAY = 10, PIN_BUTTON = 9, PIN_JSY_RX = 4, PIN_JSY_TX = 5;
static const int PIN_TC_SCK = 11, PIN_TC_SO = 13, PIN_TC_CS = 14;  // MAX6675
#endif
static const uint32_t READ_MS = 10000, REPORT_MS = 60000;
static const int MAX_DS = 4;

static OneWireBus ow(PIN_1WIRE);
static Ads1115 ads;
static Bmp280 bmp;
static Bh1750 bh;
static Max6675 tc;

static uint8_t dsRom[MAX_DS][8];
static int dsCount = 0;
static bool hasAds = false, hasBmp = false, hasBh = false, hasJsy = false, hasTc = false;
static Jsy333 jsy;

// One value sent to Zigbee: on a change of at least `step`, and at least once a minute.
struct Out {
  float step = 0.1f;
  float sent = NAN;
  uint32_t sentAt = 0;
  bool due(float v) { return isnan(sent) || fabsf(v - sent) >= step || millis() - sentAt >= REPORT_MS; }
  void done(float v) { sent = v, sentAt = millis(); }
};

static ZigbeeTempSensor *dsEp[MAX_DS];
static ZigbeeTempSensor *ntcEp[4];
static ZigbeeTempSensor *bmpTempEp;
static ZigbeePressureSensor *bmpPressEp;
static ZigbeeIlluminanceSensor *bhEp;
static ZigbeeTempSensor *tcEp;
static Out dsOut[MAX_DS], ntcOut[4], bmpTempOut, bmpPressOut, bmpHumOut, bhOut, tcOut;
static ZigbeeJsy333 *jsyEp;
static Out jsyOut[ZigbeeJsy333::N_ATTR];

static const char *model = "donoff-zsens";

static ZigbeeThermostatServer *therm;  // nullptr: the meter
static Preferences prefs;
static volatile float roomT = NAN;  // the sensor followed, NAN: not known
static volatile bool thermDirty = false;
static bool relayOn = false;
static Out thermOut;
static uint32_t runAt = 0;
static int srcFails = 0;
static bool srcFed = false;  // the sensor followed was read in this pass

static void setRelay(bool on) {
  if (on == relayOn) return;
  relayOn = on;
  digitalWrite(PIN_RELAY, on ? HIGH : LOW);
  Serial.printf("relay %s\n", on ? "on" : "off");
  if (Zigbee.connected() && therm->setRunning(on)) therm->report(EZB_ZCL_ATTR_THERMOSTAT_THERMOSTAT_RUNNING_STATE_ID);
}

// control: called from the sensor task and the main loop.
static void control() {
  static SemaphoreHandle_t m = xSemaphoreCreateMutex();
  xSemaphoreTake(m, portMAX_DELAY);
  float t = roomT, sp = therm->setpoint(), h = therm->hyst();
  if (isnan(t) || (!therm->heat() && !therm->cool())) setRelay(false);
  else if (therm->heat() ? t <= sp - h : t >= sp + h) setRelay(true);  // heat: below; cool (a fan): above
  else if (therm->heat() ? t >= sp + h : t <= sp - h) setRelay(false);
  xSemaphoreGive(m);
}

static void thermChanged() { thermDirty = true; }

static const char *modeName() { return therm->heat() ? "heat" : therm->cool() ? "cool" : "off"; }

// srcEp: the endpoint of the sensor the thermostat follows: the one chosen, or the first one found.
static uint8_t srcEp() {
  uint8_t s = therm->source();
  if (s) return s;
  return hasTc ? 50 : dsCount > 0 ? 10 : hasAds ? 20 : hasBmp ? 30 : 10;
}

static void thermRoom(bool ok, float t) {
  if (ok) srcFails = 0, roomT = t;
  else if (++srcFails >= 2) roomT = NAN;
  control();
  if (!Zigbee.connected()) return;
  float r = roomT;
  if (!isnan(r)) {
    therm->setLocal(r);
    if (thermOut.due(r) && therm->report(EZB_ZCL_ATTR_THERMOSTAT_LOCAL_TEMPERATURE_ID)) thermOut.done(r);
  }
  if (millis() - runAt >= REPORT_MS) {
    runAt = millis();
    therm->setRunning(relayOn);
    // one at a time: reports sent together fail (0x5) while the stack is still busy with the last
    static const uint16_t attrs[] = {EZB_ZCL_ATTR_THERMOSTAT_THERMOSTAT_RUNNING_STATE_ID, EZB_ZCL_ATTR_THERMOSTAT_OCCUPIED_HEATING_SETPOINT_ID,
                                     EZB_ZCL_ATTR_THERMOSTAT_SYSTEM_MODE_ID};
    for (uint16_t a : attrs) {
      delay(300);
      therm->report(a);
    }
    delay(300);
    zbReport(1, EZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, EZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID);
    delay(300);
    zbReport(1, EZB_ZCL_CLUSTER_ID_ANALOG_VALUE, EZB_ZCL_ATTR_ANALOG_VALUE_PRESENT_VALUE_ID);
  }
}

// feed: a reading of the sensor of endpoint ep, for the thermostat if it follows that one.
static void feed(uint8_t ep, bool ok, float t) {
  if (!therm || ep != srcEp()) return;
  srcFed = true;
  thermRoom(ok, t);
}

// ---- DS18B20 ----
static void findDs() {
  if (ow.stuckLow()) return;
  uint8_t rom[8];
  ow.resetSearch();
  while (dsCount < MAX_DS && ow.search(rom)) {
    if (OneWireBus::crc8(rom, 7) != rom[7] || (rom[0] != 0x28 && rom[0] != 0x10 && rom[0] != 0x22)) continue;
    memcpy(dsRom[dsCount++], rom, 8);
  }
}

static bool readDs(int i, float *t) {
  if (!ow.reset()) return false;
  ow.select(dsRom[i]);
  ow.write(0xBE);
  uint8_t d[9];
  for (int j = 0; j < 9; j++) d[j] = ow.read();
  if (OneWireBus::crc8(d, 8) != d[8]) return false;
  int16_t raw = (int16_t)(d[1] << 8 | d[0]);
  if (dsRom[i][0] == 0x10) raw <<= 3;  // DS18S20
  if (raw == 0x0550) return false;     // 85.00: the power-on value
  *t = raw / 16.0f;
  return true;
}

// ---- Zigbee ----
static void setInfo(ZigbeeEP *ep) {
  ep->setManufacturerAndModel("lab240", model);
  ep->setPowerSource(ZB_POWER_SOURCE_MAINS);
}

static ZigbeeTempSensor *tempEp(uint8_t n) {
  auto *e = new ZigbeeTempSensor(n);
  setInfo(e);
  e->setMinMaxValue(-55, 150);
  e->setTolerance(0.5);
  Zigbee.addEndpoint(e);
  return e;
}

static void sendTemp(ZigbeeTempSensor *e, Out &o, float t) {
  e->setTemperature(t);
  // straight to the coordinator: z2m binds only the first temperature endpoint, so a report to the
  // bindings from the others (NTC 20..23, extra DS18B20) goes nowhere
  if (o.due(t) && zbReport(e->getEndpoint(), EZB_ZCL_CLUSTER_ID_TEMPERATURE_MEASUREMENT,
                           EZB_ZCL_ATTR_TEMPERATURE_MEASUREMENT_MEASURED_VALUE_ID))
    o.done(t);
}

// the meter: every value on its own change, the reports spaced (sent back to back, some fail)
static void readJsy(bool z) {
  Jsy333Data d;
  if (!jsy.read(&d)) {
    Serial.println("jsy333: no answer");
    return;
  }
  Serial.printf("jsy333 U %.2f %.2f %.2f V, I %.2f %.2f %.2f A, P %ld %ld %ld / %ld W, PF %.3f %.3f %.3f, %.2f Hz, %.2f kWh\n",
                d.u[0], d.u[1], d.u[2], d.i[0], d.i[1], d.i[2], (long)d.p[0], (long)d.p[1], (long)d.p[2], (long)d.pt,
                d.pf[0], d.pf[1], d.pf[2], d.f, d.e);
  if (!z) return;
  float v[ZigbeeJsy333::N_ATTR];
  jsyEp->set(d, v);
  for (int k = 0; k < ZigbeeJsy333::N_ATTR; k++) {
    if (!jsyOut[k].due(v[k])) continue;
    if (jsyEp->report(k)) jsyOut[k].done(v[k]);
    delay(300);
  }
}

static void readAll() {
  bool z = Zigbee.connected();
  if (hasJsy) {
    readJsy(z);
    if (!z) Serial.println("(not joined)");
    return;
  }
  srcFed = false;
  if (dsCount > 0) {
    if (ow.reset()) {
      ow.skip();
      ow.write(0x44);
      delay(800);
    }
    for (int i = 0; i < dsCount; i++) {
      float t;
      bool ok = readDs(i, &t);
      if (ok) Serial.printf("ds%d %.2f C\n", i + 1, t);
      else Serial.printf("ds%d: error\n", i + 1);
      feed(10 + i, ok, t);
      if (ok && z) sendTemp(dsEp[i], dsOut[i], t);
    }
  }
#ifdef TEST_CHIP_TEMP
  if (z) sendTemp(dsEp[dsCount], dsOut[dsCount], temperatureRead());
#endif
  if (hasAds) {
    for (int ch = 0; ch < 4; ch++) {
      float t;
      bool ok = ads.temp(ch, &t);
      if (!ok) {  // open or shorted: -127, the donoff "no sensor"
        Serial.printf("ntc%d open or shorted\n", ch + 1);
        t = -127;
      } else
        Serial.printf("ntc%d %.2f C\n", ch + 1, t);
      feed(20 + ch, ok, t);
      if (z) sendTemp(ntcEp[ch], ntcOut[ch], t);
    }
  }
  if (hasBmp) {
    float t, p, h;
    bool ok = bmp.read(&t, &p, &h);
    feed(30, ok, t);
    if (ok) {
      Serial.printf("bmp280 %.2f C %.1f hPa %.1f %%\n", t, p, h);
      if (z) {
        sendTemp(bmpTempEp, bmpTempOut, t);
        if (!isnan(h)) {  // BME280: the humidity on the temperature endpoint 30
          bmpTempEp->setHumidity(h);
          if (bmpHumOut.due(h) && zbReport(30, EZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT,
                                           EZB_ZCL_ATTR_REL_HUMIDITY_MEASUREMENT_MEASURED_VALUE_ID))
            bmpHumOut.done(h);
        }
        bmpPressEp->setPressure((int16_t)lroundf(p));
        if (bmpPressOut.due(p) && zbReport(bmpPressEp->getEndpoint(), EZB_ZCL_CLUSTER_ID_PRESSURE_MEASUREMENT,
                                           EZB_ZCL_ATTR_PRESSURE_MEASUREMENT_MEASURED_VALUE_ID))
          bmpPressOut.done(p);
      }
    }
  }
  if (hasBh) {
    float lx;
    if (bh.read(&lx)) {
      Serial.printf("bh1750 %.1f lx\n", lx);
      if (z) {
        // ZCL: MeasuredValue = 10000 * log10(lx) + 1
        uint16_t mv = lx < 1 ? 0 : (uint16_t)lroundf(10000 * log10f(lx) + 1);
        bhEp->setIlluminance(mv);
        bhOut.step = fmaxf(1, (isnan(bhOut.sent) ? lx : bhOut.sent) * 0.1f);  // 10 %
        if (bhOut.due(lx) && zbReport(bhEp->getEndpoint(), EZB_ZCL_CLUSTER_ID_ILLUMINANCE_MEASUREMENT,
                                      EZB_ZCL_ATTR_ILLUMINANCE_MEASUREMENT_MEASURED_VALUE_ID))
          bhOut.done(lx);
      }
    }
  }
  if (hasTc) {
    float t;
    Max6675::Result r = tc.read(&t);
    bool ok = r == Max6675::Ok;
    if (ok) Serial.printf("tc %.2f C\n", t);
    else Serial.printf("tc: %s (raw %04x)\n", r == Max6675::Open ? "thermocouple open" : "no answer", tc.raw);
    feed(50, ok, t);
    if (z) sendTemp(tcEp, tcOut, !ok ? -127 : t > 327 ? 327 : t);
  }
  if (therm && !srcFed) thermRoom(false, NAN);  // the sensor followed is not on the board
  if (!z) Serial.println("(not joined)");
}

static void sensorTask(void *) {
  for (;;) {
    readAll();
    delay(READ_MS);
  }
}

// announce: Device_annce to the network, so zigbee2mqtt (and the bridge) see the device has started.
static void announce() {
  if (!esp_zigbee_lock_acquire(portMAX_DELAY)) return;
  ezb_zdo_device_annce_req_t req = {};
  ezb_err_t err = ezb_zdo_device_annce_req(&req);
  esp_zigbee_lock_release();
  Serial.printf("zigbee: announced (%d)\n", (int)err);
}

static void checkButton() {
  if (digitalRead(PIN_BUTTON) != LOW) return;
  uint32_t t0 = millis();
  while (digitalRead(PIN_BUTTON) == LOW) {
    if (millis() - t0 > 5000) {
      Serial.println("button: factory reset, leaving the network");
      delay(100);
      Zigbee.factoryReset();
    }
    delay(50);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_RELAY, OUTPUT);
  digitalWrite(PIN_RELAY, LOW);
  pinMode(PIN_BUTTON, INPUT_PULLUP);
  zbLed(true);
  ow.begin();
  // the lines idle high through the module's pull-ups: 0 here means no pull-up, no power or a short
  pinMode(PIN_SDA, INPUT);
  pinMode(PIN_SCL, INPUT);
  delay(5);
  Serial.printf("i2c idle: SDA %d SCL %d\n", digitalRead(PIN_SDA), digitalRead(PIN_SCL));
  Wire.begin(PIN_SDA, PIN_SCL, 100000);
  delay(1000);
  // every address that answers on the bus, to check the wiring
  Serial.printf("i2c SDA GPIO%d SCL GPIO%d:", PIN_SDA, PIN_SCL);
  int answered = 0;
  for (uint8_t a = 0x08; a < 0x78; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf(" %02x", a);
      answered++;
    }
  }
  Serial.println();
  // a line without a pull-up acks every address, and the reads that follow crash the I2C driver:
  // such a bus is left alone, the other sensors go on
  bool i2cOk = answered <= 8;
  if (!i2cOk) {
    Serial.printf("i2c: %d addresses answer: no pull-up on a line? the bus is not used\n", answered);
    Wire.end();
  }

  findDs();
  if (i2cOk) {
    hasAds = ads.find();
    hasBmp = bmp.find();
    hasBh = bh.find();
  }
  tc.begin(PIN_TC_SCK, PIN_TC_CS, PIN_TC_SO);
  hasTc = tc.find();
  jsy.begin(PIN_JSY_RX, PIN_JSY_TX);
  hasJsy = jsy.find();
  if (hasJsy) model = "donoff-zjsy333";
  Serial.printf("\nlab240 %s: ds18b20 %d, ads1115 %02x, bmp280 %02x (chip %02x), bh1750 %02x, max6675 %d, jsy333 %d\n", model, dsCount,
                ads.addr, bmp.addr, bmp.chipId, bh.addr, hasTc, hasJsy);

  if (!Zigbee.role(ZIGBEE_ROUTER)) {
    Serial.println("zigbee: init failed, restarting");
    delay(1000);
    ESP.restart();
  }
  if (hasJsy) {
    jsyEp = new ZigbeeJsy333(1);
    setInfo(jsyEp);
    Zigbee.addEndpoint(jsyEp);
    // the steps of a new report: V, A, W, power factor, Hz, total W, kWh
    static const float step[] = {1, 1, 1, 0.05f, 0.05f, 0.05f, 10, 10, 10, 0.02f, 0.02f, 0.02f, 0.05f, 10, 0.01f};
    for (int k = 0; k < ZigbeeJsy333::N_ATTR; k++) jsyOut[k].step = step[k];
    dsCount = 0, hasAds = hasBmp = hasBh = hasTc = false;  // the meter only
  } else {
    prefs.begin("therm", false);
    float sp = prefs.getFloat("sp", 20);
    uint8_t mode = prefs.getUChar("mode", prefs.getBool("heat", false) ? EZB_ZCL_THERMOSTAT_SYSTEM_MODE_HEAT : 0);
    float hyst = prefs.getFloat("hyst", 0.5f);
    uint8_t src = prefs.getUChar("src", 0);
    therm = new ZigbeeThermostatServer(1, sp, mode, hyst, src);
    setInfo(therm);
    therm->onChange(thermChanged);
    Zigbee.addEndpoint(therm);
    Serial.printf("thermostat: setpoint %.1f, %s, hysteresis %.1f, sensor %u (endpoint %u)\n", sp, modeName(), hyst, src,
                  srcEp());
  }
  // nothing found: one DS18B20 endpoint, so the device has a model and an endpoint all the same
  int nDs = (dsCount == 0 && !hasAds && !hasBmp && !hasBh && !hasTc && !hasJsy) ? 1 : dsCount;
  for (int i = 0; i < nDs; i++) dsEp[i] = tempEp(10 + i);
#ifdef TEST_CHIP_TEMP  // a test: the chip temperature as a second DS18B20
  dsEp[nDs] = tempEp(10 + nDs);
#endif
  if (hasAds)
    for (int ch = 0; ch < 4; ch++) ntcEp[ch] = tempEp(20 + ch);
  if (hasBmp) {
    bmpTempEp = tempEp(30);
    if (bmp.hasHumidity()) {
      bmpTempEp->addHumiditySensor(0, 100, 1);
      bmpHumOut.step = 1;
    }
    bmpPressEp = new ZigbeePressureSensor(31);
    setInfo(bmpPressEp);
    bmpPressEp->setMinMaxValue(300, 1100);
    bmpPressEp->setTolerance(1);
    Zigbee.addEndpoint(bmpPressEp);
    bmpPressOut.step = 1;
  }
  if (hasTc) {
    tcEp = tempEp(50);
    tcEp->setMinMaxValue(0, 327);  // the ZCL temperature is int16 in 0.01 C: up to 327.67
    tcOut.step = 0.5f;
  }
  if (hasBh) {
    bhEp = new ZigbeeIlluminanceSensor(40);
    setInfo(bhEp);
    bhEp->setMinMaxValue(0, 50000);
    bhEp->setTolerance(1);
    Zigbee.addEndpoint(bhEp);
  }
  if (!Zigbee.begin()) {
    Serial.println("zigbee: start failed, restarting");
    delay(1000);
    ESP.restart();
  }
  Serial.println("zigbee: started");
  xTaskCreate(sensorTask, "sensors", 6144, NULL, 5, NULL);
}

void loop() {
  static bool was = false;
  bool now = Zigbee.connected();
  if (now != was) {
    Serial.println(now ? "zigbee: joined" : "zigbee: not joined");
    if (now) announce();
    was = now;
  }
  checkButton();
  // bench checks over USB: "1" / "0" switches the relay while the thermostat is off, "L" / "l" the RGB LED
  while (Serial.available()) {
    int c = Serial.read();
#ifdef RGB_BUILTIN
    if (c == 'L' || c == 'l') {  // the RGB LED on / off
      zbLed(c == 'L');
      Serial.printf("led %s\n", c == 'L' ? "on" : "off");
      continue;
    }
#endif
    if (c != '0' && c != '1') continue;
    if (therm && (therm->heat() || therm->cool())) {
      Serial.println("relay: the thermostat is on, it drives the relay");
      continue;
    }
    digitalWrite(PIN_RELAY, c == '1' ? HIGH : LOW);
    Serial.printf("relay GPIO%d = %c\n", PIN_RELAY, c);
  }
  if (therm && thermDirty) {
    thermDirty = false;
    float sp = therm->setpoint();
    prefs.putFloat("sp", sp);
    prefs.putUChar("mode", therm->mode());
    float hyst = therm->hyst();
    prefs.putFloat("hyst", hyst);
    uint8_t src = therm->source();
    if (src != prefs.getUChar("src", 0)) {  // another sensor: its temperature comes with the next reading
      prefs.putUChar("src", src);
      roomT = NAN, srcFails = 0;
    }
    Serial.printf("thermostat: setpoint %.1f, %s, hysteresis %.1f, sensor %u (endpoint %u)\n", sp, modeName(), hyst, src,
                  srcEp());
    control();
    runAt = 0;  // report the state again at the next reading
  }
  delay(100);
}
