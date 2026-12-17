// JSY-MK-333 test: Modbus RTU unit 1, 9600 8N1, UART RX GPIO4 / TX GPIO5.
// Every 3 s reads holding registers 0x0100..0x012F (fn 3, two requests of 24)
// and prints the raw words and the known values. Relay GPIO10 is held low.
#include <Arduino.h>

static const int PIN_RX = 4, PIN_TX = 5, PIN_RELAY = 10;
static const uint8_t UNIT = 1;
static uint16_t regs[48];

static uint16_t crc16(const uint8_t* p, size_t n) {
  uint16_t c = 0xFFFF;
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; i++) c = (c & 1) ? (c >> 1) ^ 0xA001 : c >> 1;
  }
  return c;
}

static void hex(const char* tag, const uint8_t* p, size_t n) {
  Serial.printf("%s (%u):", tag, (unsigned)n);
  for (size_t i = 0; i < n; i++) Serial.printf(" %02x", p[i]);
  Serial.println();
}

// Reads n registers from addr into out; true on a valid answer.
static bool readRegs(uint16_t addr, uint8_t n, uint16_t* out) {
  uint8_t q[8] = {UNIT, 3, (uint8_t)(addr >> 8), (uint8_t)addr, 0, n};
  uint16_t c = crc16(q, 6);
  q[6] = c & 0xFF;
  q[7] = c >> 8;
  while (Serial1.available()) Serial1.read();
  Serial1.write(q, 8);
  Serial1.flush();

  uint8_t r[128];
  size_t len = 0;
  uint32_t t0 = millis(), last = t0;
  while (millis() - t0 < 1000 && len < sizeof r) {
    if (Serial1.available()) {
      r[len++] = Serial1.read();
      last = millis();
    } else if (len && millis() - last > 20) {
      break;
    }
  }
  if (!len) {
    Serial.printf("0x%04x x%u: no answer\n", addr, n);
    return false;
  }
  // skip an echo of the request (half-duplex adapters)
  size_t s = 0;
  if (len >= 8 && memcmp(r, q, 8) == 0) s = 8;
  uint8_t* a = r + s;
  size_t al = len - s;
  size_t want = 5 + 2 * n;
  if (al < want || a[0] != UNIT || a[1] != 3 || a[2] != 2 * n ||
      crc16(a, want - 2) != (uint16_t)(a[want - 2] | a[want - 1] << 8)) {
    hex("bad answer", r, len);
    return false;
  }
  for (int i = 0; i < n; i++) out[i] = a[3 + 2 * i] << 8 | a[4 + 2 * i];
  return true;
}

void setup() {
  pinMode(PIN_RELAY, OUTPUT);
  digitalWrite(PIN_RELAY, LOW);
  Serial.begin(115200);
  Serial1.begin(9600, SERIAL_8N1, PIN_RX, PIN_TX);
  delay(1500);
  Serial.printf("\njsy333 test: unit %u 9600 8N1, RX GPIO%d TX GPIO%d\n", UNIT, PIN_RX, PIN_TX);
}

void loop() {
  bool ok = readRegs(0x0100, 24, regs);
  delay(100);
  ok = readRegs(0x0118, 24, regs + 24) && ok;
  if (ok) {
    for (int i = 0; i < 48; i += 8) {
      Serial.printf("%04x:", 0x0100 + i);
      for (int j = 0; j < 8; j++) Serial.printf(" %04x", regs[i + j]);
      Serial.println();
    }
    Serial.printf("U %.2f %.2f %.2f V  I %.2f %.2f %.2f A  P %u W  E %.2f kWh (hi first) %.2f (lo first)\n",
                  regs[0] / 100.0, regs[1] / 100.0, regs[2] / 100.0, regs[3] / 100.0, regs[4] / 100.0,
                  regs[5] / 100.0, regs[10], ((uint32_t)regs[32] << 16 | regs[33]) / 100.0,
                  ((uint32_t)regs[33] << 16 | regs[32]) / 100.0);
  }
  delay(3000);
}
