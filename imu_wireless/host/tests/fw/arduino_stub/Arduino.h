// Minimal Arduino stand-in for compiling bno085.cpp / pca9546a.h on the PC (bno085_resume_check.cpp).
#pragma once
#include <cstdint>
#include <cstring>
#include <cstdio>
#include <algorithm>
using std::min;
using std::max;
#define HIGH 1
#define LOW 0
#define INPUT_PULLUP 2
#define OUTPUT 1
extern uint32_t fakeNowUs;
extern int rstPulses;                     // falling edges written to any pin
inline uint32_t micros() { return fakeNowUs; }
inline void delayMicroseconds(uint32_t us) { fakeNowUs += us; }
inline void pinMode(int, int) {}
void digitalWrite(int pin, int level);
inline int digitalRead(int) { return HIGH; }
