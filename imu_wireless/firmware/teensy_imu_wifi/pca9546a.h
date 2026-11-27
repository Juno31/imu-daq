// Adafruit PCA9546A 4-channel I2C switch (product 5664, STEMMA QT). Address 0x70 with A0-A2 open.
// The chip has one control register: bit n = channel n connected. Exactly one channel is switched on at a time, and the
// register is read back to check it really switched (a missed write would otherwise talk to the wrong IMU).
#pragma once
#include <Arduino.h>
#include <Wire.h>

struct Pca9546a {
  TwoWire* w = nullptr;
  uint8_t addr = 0x70;
  int8_t rstPin = -1;              // optional: mux RST pad -> a Teensy pin (low = all channels off, chip reset)
  int8_t cur = -1;                 // channel switched on now, as far as we know
  bool known = false;              // false after any error: the next select writes and verifies again
  uint32_t errors = 0;

  void begin() {
    if (rstPin >= 0) { pinMode(rstPin, OUTPUT); digitalWrite(rstPin, HIGH); }
    known = false;
  }
  bool writeMask(uint8_t mask) {
    w->beginTransmission(addr);
    w->write(mask);
    if (w->endTransmission() != 0) { errors++; known = false; return false; }
    return true;
  }
  // switch to channel ch (0..3): nothing to do when it is already on, a plain write while all is well,
  // write + read back after an error (verify)
  bool select(uint8_t ch) {
    if (known && cur == (int8_t)ch) return true;
    if (!known) return verify(ch);
    if (!writeMask(1 << ch)) return false;
    cur = ch;
    return true;
  }
  // write the channel and read the control register back
  bool verify(uint8_t ch) {
    known = false;
    if (!writeMask(1 << ch)) return false;
    if (w->requestFrom(addr, (uint8_t)1) != 1 || w->available() < 1) { while (w->available()) w->read(); errors++; return false; }
    uint8_t v = w->read();
    if ((v & 0x0F) != (1 << ch)) { errors++; return false; }
    cur = ch; known = true;
    return true;
  }
  bool off() { known = false; cur = -1; return writeMask(0); }
  bool present() { w->beginTransmission(addr); return w->endTransmission() == 0; }
  void hardReset() {                // only with rstPin wired
    if (rstPin < 0) return;
    digitalWrite(rstPin, LOW); delayMicroseconds(10); digitalWrite(rstPin, HIGH);
    known = false; cur = -1;
  }
  void invalidate() { known = false; }
};
