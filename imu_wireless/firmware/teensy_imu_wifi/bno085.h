// Adafruit BNO085 (product 4754) over I2C behind a PCA9546A channel: SHTP transport + game rotation vector.
//
// Each IMU runs its own small state machine, one short I2C transaction per step, so a missing or stuck IMU never holds
// up the others:
//   START   switch the mux channel (read back), find the IMU at 0x4A (Adafruit default) or 0x4B, reset it
//           (soft reset over SHTP, or the RST pin when wired)
//   BOOT    read away its start-up messages until "reset complete" (it needs ~100 ms before it answers)
//   CONFIG  send Set Feature: game rotation vector every REPORT_US
//   WAIT    until the first quaternion arrives (else configure again, then reset again)
//   RUN     poll when the next report is due; a reset of the IMU itself, too many I2C errors, or no report for
//           LOST_US sends it back to START. Failed starts are retried every second, forever.
// Reading follows the SHTP rules: a 4-byte header read gives the packet length, then (after a short pause, because
// a BNO08x answers a read that comes right after another with zeros) the packet is read with its own header again.
#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "pca9546a.h"

struct I2cBus {                         // one Teensy I2C port and the mux on it
  TwoWire* w;
  const char* name;
  Pca9546a mux;
  uint32_t runHz, bootHz, hz = 0;
  uint32_t errors = 0, transfers = 0;
  uint8_t rr = 0;                        // round robin over its IMUs
  void speed(uint32_t f) { if (f != hz) { w->setClock(f); hz = f; } }
};

class Bno085 {
public:
  enum Phase : uint8_t { RETRY, START, BOOT, CONFIG, WAIT, RUN };
  Bno085(const char* n, I2cBus* b, uint8_t c, int8_t intP = -1, int8_t rstP = -1) : name(n), bus(b), ch(c), intPin(intP), rstPin(rstP) {}
  const char* name;
  I2cBus* bus;
  uint8_t ch;
  int8_t intPin, rstPin;                // optional INT (low = data waiting) and RST pins; -1 = not wired

  uint8_t addr = 0;
  Phase phase = RETRY;
  const char* reason = "starting";      // for the PC: ok / nomux / noimu / nostart / lost / starting
  float q[4] = {1, 0, 0, 0};
  uint8_t accuracy = 0;                 // status bits of the last report (0 unreliable .. 3 high)
  bool fresh = false;                   // a new quaternion since the last frame
  uint32_t lastRepUs = 0;
  uint32_t reports = 0, reportsWin = 0, errors = 0, resets = 0, polls = 0, emptyPolls = 0, starts = 0;
  // start-up diagnostics of the last attempt (printed by 's')
  const char* failedIn = "-";           // BOOT (no start-up messages) / WAIT (no report after Set Feature) / ...
  uint16_t bootPkts = 0;                // packets read while booting
  uint8_t lastChan = 0xFF, lastLen = 0; // channel / length of the last packet read
  bool sawReset = false, sawFeature = false;
  uint8_t lastHead[20];                 // first bytes of the last packet read
  uint16_t lastHdrLen = 0;              // length the last header read announced

  static uint32_t reportUs;             // report interval asked from the IMU
  static uint32_t gapUs;                // pause between the header read and the packet read
  static uint32_t lostUs;               // no report for this long while running = lost
  static void (*onState)(Bno085&);      // called when reason changes (the .ino prints "@pod ...")

  void begin(uint32_t now, uint32_t firstDelayUs);
  void restart(uint32_t now) { setReason("starting", false); phase = RETRY; pending = 0; nextUs = now; }
  bool ok() const { return phase == RUN; }
  bool step(uint32_t now);              // at most one I2C transaction; true if it used the bus

private:
  uint32_t nextUs = 0, phaseUs = 0, quietUs = 0;
  uint16_t pending = 0;                 // packet length from the last header read: the packet is read next
  uint8_t seq[6] = {0, 0, 0, 0, 0, 0};  // SHTP sequence number per channel (host -> IMU)
  uint8_t errRun = 0, tries = 0, duds = 0;
  bool resetSeen = false, gotAny = false;
  uint8_t pkt[256];
  uint16_t pktLen = 0;

  int readHeader();
  int readPacket();
  bool writePacket(uint8_t chan, const uint8_t* p, uint8_t n);
  bool parse(uint32_t now);
  void noData(uint32_t now);
  void ioError(uint32_t now);
  void fail(const char* why, uint32_t now, uint32_t waitUs);
  void setReason(const char* r, bool force);
};
