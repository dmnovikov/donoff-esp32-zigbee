// lab240 Zigbee sensor on ESP32-H2: one firmware, the sensors found at start.
//
// Found at start:
//   DS18B20 on 1-Wire GPIO1 (up to 4)   endpoints 10..13  temperature
//   ADS1115 on I2C, 4 NTC thermistors   endpoints 20..23  temperature
//   BMP280 on I2C                       endpoint 30 temperature, 31 pressure
//   BH1750 on I2C                       endpoint 40       illuminance
// The model is the main device found, in this order: ADS1115 donoff-zntc4, DS18B20 donoff-zds1820,
// BMP280 donoff-zbmp280, BH1750 donoff-zbh1750; nothing found: donoff-zds1820 with one endpoint 10.
// zigbee2mqtt learns the model and the endpoints at the interview; the z2m-donoff bridge asks for
// one again when the device announces itself: it does at every start (a router back in its network
// sends no announcement by itself).
//
// Pins: GPIO1 1-Wire (4.7k to 3.3 V), GPIO12 SDA, GPIO22 SCL, GPIO10 relay (held low = off),
// GPIO9 BOOT button: hold 5 s -> leave the network.
#include <Arduino.h>
#include <Wire.h>
#include "Zigbee.h"
#include "onewire.h"
#include "i2cdev.h"
#include "ezbee/zdo/zdo_dev_srv_disc.h"

static const int PIN_1WIRE = 1, PIN_SDA = 12, PIN_SCL = 22, PIN_RELAY = 10, PIN_BUTTON = 9;
static const uint32_t READ_MS = 10000, REPORT_MS = 60000;
static const int MAX_DS = 4;

static OneWireBus ow(PIN_1WIRE);
static Ads1115 ads;
static Bmp280 bmp;
static Bh1750 bh;

static uint8_t dsRom[MAX_DS][8];
static int dsCount = 0;
static bool hasAds = false, hasBmp = false, hasBh = false;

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
static Out dsOut[MAX_DS], ntcOut[4], bmpTempOut, bmpPressOut, bhOut;

static const char *model = "donoff-zds1820";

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
  if (o.due(t) && e->reportTemperature()) o.done(t);
}

static void readAll() {
  bool z = Zigbee.connected();
  if (dsCount > 0) {
    if (ow.reset()) {
      ow.skip();
      ow.write(0x44);
      delay(800);
    }
    for (int i = 0; i < dsCount; i++) {
      float t;
      if (!readDs(i, &t)) {
        Serial.printf("ds%d: error\n", i + 1);
        continue;
      }
      Serial.printf("ds%d %.2f C\n", i + 1, t);
      if (z) sendTemp(dsEp[i], dsOut[i], t);
    }
  }
#ifdef TEST_CHIP_TEMP
  if (z) sendTemp(dsEp[dsCount], dsOut[dsCount], temperatureRead());
#endif
  if (hasAds) {
    for (int ch = 0; ch < 4; ch++) {
      float t;
      if (!ads.temp(ch, &t)) continue;  // open or shorted: not sent
      Serial.printf("ntc%d %.2f C\n", ch + 1, t);
      if (z) sendTemp(ntcEp[ch], ntcOut[ch], t);
    }
  }
  if (hasBmp) {
    float t, p;
    if (bmp.read(&t, &p)) {
      Serial.printf("bmp280 %.2f C %.1f hPa\n", t, p);
      if (z) {
        sendTemp(bmpTempEp, bmpTempOut, t);
        bmpPressEp->setPressure((int16_t)lroundf(p));
        if (bmpPressOut.due(p) && bmpPressEp->report()) bmpPressOut.done(p);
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
        if (bhOut.due(lx) && bhEp->report()) bhOut.done(lx);
      }
    }
  }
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
  ow.begin();
  Wire.begin(PIN_SDA, PIN_SCL, 100000);
  delay(1000);

  findDs();
  hasAds = ads.find();
  hasBmp = bmp.find();
  hasBh = bh.find();
  if (hasAds) model = "donoff-zntc4";
  else if (dsCount > 0) model = "donoff-zds1820";
  else if (hasBmp) model = "donoff-zbmp280";
  else if (hasBh) model = "donoff-zbh1750";
  Serial.printf("\nlab240 %s: ds18b20 %d, ads1115 %02x, bmp280 %02x, bh1750 %02x\n", model, dsCount, ads.addr,
                bmp.addr, bh.addr);

  if (!Zigbee.role(ZIGBEE_ROUTER)) {
    Serial.println("zigbee: init failed, restarting");
    delay(1000);
    ESP.restart();
  }
  // nothing found: one DS18B20 endpoint, so the device has a model and an endpoint all the same
  int nDs = (dsCount == 0 && !hasAds && !hasBmp && !hasBh) ? 1 : dsCount;
  for (int i = 0; i < nDs; i++) dsEp[i] = tempEp(10 + i);
#ifdef TEST_CHIP_TEMP  // a test: the chip temperature as a second DS18B20
  dsEp[nDs] = tempEp(10 + nDs);
#endif
  if (hasAds)
    for (int ch = 0; ch < 4; ch++) ntcEp[ch] = tempEp(20 + ch);
  if (hasBmp) {
    bmpTempEp = tempEp(30);
    bmpPressEp = new ZigbeePressureSensor(31);
    setInfo(bmpPressEp);
    bmpPressEp->setMinMaxValue(300, 1100);
    bmpPressEp->setTolerance(1);
    Zigbee.addEndpoint(bmpPressEp);
    bmpPressOut.step = 1;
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
  delay(100);
}
