// I2C port stand-in: the transfers go to the simulated bus in bno085_resume_check.cpp.
#pragma once
#include <Arduino.h>
#include <vector>
struct TwoWire {
  uint8_t txAddr = 0; std::vector<uint8_t> tx, rx; size_t rp = 0;
  void setClock(uint32_t) {}
  void beginTransmission(uint8_t a) { txAddr = a; tx.clear(); }
  void write(uint8_t b) { tx.push_back(b); }
  void write(const uint8_t* p, size_t n) { tx.insert(tx.end(), p, p + n); }
  uint8_t endTransmission();
  uint8_t requestFrom(uint8_t addr, uint8_t n);
  int available() { return (int)(rx.size() - rp); }
  uint8_t read() { return rp < rx.size() ? rx[rp++] : 0xFF; }
};
