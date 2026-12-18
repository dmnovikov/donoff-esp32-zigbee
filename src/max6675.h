// MAX6675: a type K thermocouple, 0..1023.75 C in 0.25 C, on any three pins (software SPI), as in donoff2
// (dmax6675.h, hw/dsensor_max6675.h). One read is 16 bits, MSB first: bit 15 always 0, bits 14..3 the
// temperature, bit 2 the thermocouple is open, bit 1 always 0 (the device ID). Raising CS starts a
// conversion (220 ms), so every read also starts the next one. SO has a pull-up: no chip reads all ones.
#pragma once
#include <Arduino.h>

class Max6675 {
 public:
  enum Result : uint8_t { Ok, Open, NoDevice };

  void begin(int sck, int cs, int so) {
    sck_ = sck, cs_ = cs, so_ = so;
    pinMode(cs_, OUTPUT);
    digitalWrite(cs_, HIGH);
    pinMode(sck_, OUTPUT);
    digitalWrite(sck_, LOW);
    pinMode(so_, INPUT_PULLUP);
  }

  // find: a chip answers (an open thermocouple counts: the chip is there).
  bool find() {
    delay(250);  // the first conversion after power-on
    float t;
    return read(&t) != NoDevice;
  }

  // read: the temperature in C; a single bad word was seen on the bench: once more.
  Result read(float *t) {
    Result r = decode(read16(), t);
    if (r == NoDevice) {
      delayMicroseconds(10);
      r = decode(read16(), t);
    }
    return r;
  }

  uint16_t raw = 0;  // the last word, for the log

 private:
  int sck_ = -1, cs_ = -1, so_ = -1;

  Result decode(uint16_t v, float *t) {
    raw = v;
    if (v & 0x8002) return NoDevice;  // nothing answered: all ones
    if (v & 0x0004) return Open;
    *t = (v >> 3) * 0.25f;
    return Ok;
  }

  uint16_t read16() {
    digitalWrite(cs_, LOW);
    delayMicroseconds(2);
    uint16_t v = 0;
    for (int i = 15; i >= 0; i--) {  // a bit is out after the falling edge, read while SCK is high
      digitalWrite(sck_, HIGH);
      delayMicroseconds(2);
      if (digitalRead(so_)) v |= 1u << i;
      digitalWrite(sck_, LOW);
      delayMicroseconds(2);
    }
    digitalWrite(cs_, HIGH);
    return v;
  }
};
