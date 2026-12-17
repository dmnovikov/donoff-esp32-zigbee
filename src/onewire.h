// Minimal bit-banged 1-Wire master on an open-drain GPIO (ESP-IDF gpio driver).
// Timings: standard speed, values from Maxim AN126.
#pragma once
#include <Arduino.h>
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>

class OneWireBus {
 public:
  explicit OneWireBus(int pin) : pin_((gpio_num_t)pin) {}

  void begin() {
    gpio_config_t c = {};
    c.pin_bit_mask = 1ULL << pin_;
    c.mode = GPIO_MODE_INPUT_OUTPUT_OD;
    c.pull_up_en = GPIO_PULLUP_ENABLE;  // weak help only, the bus needs 4.7k
    gpio_config(&c);
    gpio_set_level(pin_, 1);
  }

  // true if a device answered with a presence pulse
  bool reset() {
    portENTER_CRITICAL(&mux_);
    gpio_set_level(pin_, 0);
    ets_delay_us(480);
    gpio_set_level(pin_, 1);
    ets_delay_us(70);
    int p = gpio_get_level(pin_);
    portEXIT_CRITICAL(&mux_);
    ets_delay_us(410);
    return p == 0;
  }

  // the bus stays low with no device driving it: a short or no pull-up
  bool stuckLow() { return gpio_get_level(pin_) == 0; }

  void writeBit(int b) {
    portENTER_CRITICAL(&mux_);
    gpio_set_level(pin_, 0);
    ets_delay_us(b ? 6 : 60);
    gpio_set_level(pin_, 1);
    portEXIT_CRITICAL(&mux_);
    ets_delay_us(b ? 64 : 10);
  }

  int readBit() {
    portENTER_CRITICAL(&mux_);
    gpio_set_level(pin_, 0);
    ets_delay_us(6);
    gpio_set_level(pin_, 1);
    ets_delay_us(9);
    int b = gpio_get_level(pin_);
    portEXIT_CRITICAL(&mux_);
    ets_delay_us(55);
    return b;
  }

  void write(uint8_t v) { for (int i = 0; i < 8; i++) writeBit((v >> i) & 1); }
  uint8_t read() {
    uint8_t v = 0;
    for (int i = 0; i < 8; i++) v |= readBit() << i;
    return v;
  }

  // ROM search (Maxim AN187). Returns false when no more devices.
  void resetSearch() { lastDisc_ = 0; lastDev_ = false; }
  bool search(uint8_t rom[8]) {
    if (lastDev_ || !reset()) { resetSearch(); return false; }
    write(0xF0);
    int lastZero = 0;
    for (int bit = 1; bit <= 64; bit++) {
      int a = readBit(), b = readBit();
      if (a && b) { resetSearch(); return false; }
      int dir;
      if (a != b) dir = a;
      else {
        if (bit < lastDisc_) dir = (rom_[(bit - 1) / 8] >> ((bit - 1) % 8)) & 1;
        else dir = (bit == lastDisc_);
        if (!dir) lastZero = bit;
      }
      if (dir) rom_[(bit - 1) / 8] |= 1 << ((bit - 1) % 8);
      else rom_[(bit - 1) / 8] &= ~(1 << ((bit - 1) % 8));
      writeBit(dir);
    }
    lastDisc_ = lastZero;
    if (lastDisc_ == 0) lastDev_ = true;
    memcpy(rom, rom_, 8);
    return true;
  }

  void select(const uint8_t rom[8]) { write(0x55); for (int i = 0; i < 8; i++) write(rom[i]); }
  void skip() { write(0xCC); }

  static uint8_t crc8(const uint8_t* p, int n) {
    uint8_t crc = 0;
    while (n--) {
      uint8_t in = *p++;
      for (int i = 0; i < 8; i++) {
        uint8_t mix = (crc ^ in) & 1;
        crc >>= 1;
        if (mix) crc ^= 0x8C;
        in >>= 1;
      }
    }
    return crc;
  }

 private:
  gpio_num_t pin_;
  portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;
  uint8_t rom_[8] = {};
  int lastDisc_ = 0;
  bool lastDev_ = false;
};
