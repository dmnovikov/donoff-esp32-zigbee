// Reads every DS18B20 on GPIO1 and prints the ROM code and temperature every 2 s.
#include <Arduino.h>
#include "onewire.h"

static const int PIN_1WIRE = 1;
static const int PIN_RELAY = 10;
static int relay = 0;
static OneWireBus ow(PIN_1WIRE);

void setup() {
  Serial.begin(115200);
  delay(1500);
  ow.begin();
  pinMode(PIN_RELAY, OUTPUT);
  digitalWrite(PIN_RELAY, LOW);
  Serial.printf("relay GPIO%d = 0; send 1 / 0 to switch\n", PIN_RELAY);
  Serial.printf("\ndonoff-esp32-zigbee ds18b20 test, pin GPIO%d\n", PIN_1WIRE);
}

// '1' -> relay pin high, '0' -> low; prints the pin level read back.
static void pollRelay() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c != '0' && c != '1') continue;
    relay = c - '0';
    digitalWrite(PIN_RELAY, relay);
    Serial.printf("relay GPIO%d set %d, reads %d\n", PIN_RELAY, relay, digitalRead(PIN_RELAY));
  }
}

void loop() {
  pollRelay();
  uint8_t rom[8];
  int n = 0;
  if (ow.stuckLow()) {
    Serial.println("1-wire: line held low (short to GND or no pull-up)");
    delay(2000);
    return;
  }
  if (!ow.reset()) {
    Serial.println("1-wire: no presence pulse (no sensor?)");
    delay(2000);
    return;
  }
  ow.skip();
  ow.write(0x44);            // convert T, all sensors
  for (int i = 0; i < 8; i++) { delay(100); pollRelay(); }  // 12-bit conversion
  ow.resetSearch();
  while (ow.search(rom)) {
    n++;
    if (OneWireBus::crc8(rom, 7) != rom[7]) { Serial.println("rom crc error"); continue; }
    uint8_t d[9];
    ow.reset(); ow.select(rom); ow.write(0xBE);
    for (int i = 0; i < 9; i++) d[i] = ow.read();
    Serial.printf("%02x%02x%02x%02x%02x%02x%02x%02x ", rom[0], rom[1], rom[2], rom[3], rom[4], rom[5], rom[6], rom[7]);
    if (OneWireBus::crc8(d, 8) != d[8]) { Serial.println("scratchpad crc error"); continue; }
    int16_t raw = (int16_t)(d[1] << 8 | d[0]);
    if (rom[0] == 0x10) raw <<= 3;   // DS18S20: 9-bit, 0.5 °C
    Serial.printf("%.2f C  relay=%d\n", raw / 16.0, relay);
  }
  if (n == 0) Serial.println("1-wire: presence, but search found nothing");
  delay(1200);
}
