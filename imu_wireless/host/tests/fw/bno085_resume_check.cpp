// Firmware 2.4 / 2.6, bno085.cpp on the PC (g++) against a simulated I2C bus: one PCA9546A and one BNO085 on channel 0.
// Run by host/tests/test_fw_bno085_resume.py. What is checked: an IMU lost while running is reset only when it has to
// be, and the firmware reports truthfully whether its heading survived.
//
// The simulated BNO085 follows the SH-2 behaviour the firmware relies on: after a reset (command or power) it queues
// its advertisement (channel 0) and "reset complete" (channel 1, 0x01) and sends NO sensor reports until it gets
// Set Feature again; while a feature is on it has one game rotation vector packet ready every interval.
// "epoch" counts its restarts: the heading of the game rotation vector is new with every epoch.
#include <Arduino.h>
#include <Wire.h>
#include <deque>
#include <string>
#include "bno085.h"

uint32_t fakeNowUs = 1000;
int rstPulses = 0;
static int pinLevel[64];
struct SimImu;
static SimImu* imuOnRst = nullptr; static int rstPinNo = -1;

struct SimImu {
  bool hung = false;                      // does not answer at all (needs a reset pulse / power cycle)
  bool enabled = false; uint32_t interval = 0, lastRep = 0;
  int epoch = 0, hostResets = 0, setFeatures = 0, pidAsks = 0;
  uint8_t cause = 1;                      // SH-2 reset cause of its last start: 1 power-on, 2 internal (command), 4 RST pin
  std::deque<std::vector<uint8_t>> q;
  void restart() { epoch++; enabled = false; q.clear();
    q.push_back({24, 0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19});   // advertisement (cut short)
    q.push_back({5, 0, 1, 0, 1}); }                                                              // reset complete
  void powerDip() { restart(); hung = false; cause = 1; }
  void write(const std::vector<uint8_t>& p) {
    if (p.size() < 5) return;
    if (p[2] == 1 && p[4] == 1) { hostResets++; restart(); cause = 2; }
    if (p[2] == 2 && p[4] == 0xF9) {      // Product ID Request -> Response (SH-2 6.3.2): F8, reset cause, sw 3.2 .. patch 13
      pidAsks++;
      q.push_back({20, 0, 2, 0, 0xF8, cause, 3, 2, 0, 0, 0, 0, 0, 0, 0, 0, 13, 0, 0, 0});
    }
    if (p[2] == 2 && p[4] == 0xFD && p[5] == 0x08) {
      setFeatures++;
      interval = p[9] | p[10] << 8 | p[11] << 16 | (uint32_t)p[12] << 24;
      enabled = interval > 0; lastRep = fakeNowUs;
    }
  }
  void fill() {
    if (q.empty() && enabled && fakeNowUs - lastRep >= interval) {
      lastRep = fakeNowUs;
      std::vector<uint8_t> r = {21, 0, 3, 0, 0xFB, 0, 0, 0, 0, 0x08, 0, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0x40};  // GRV, q = (1,0,0,0), accuracy 3
      r[13] = (uint8_t)epoch;             // qi carries the epoch, so the test can see which heading a report belongs to
      q.push_back(r);
    }
  }
  std::vector<uint8_t> read(int n) {
    fill();
    std::vector<uint8_t> out(n, 0);
    if (q.empty()) return out;            // nothing waiting: zeros
    auto& p = q.front();
    for (int i = 0; i < n && i < (int)p.size(); i++) out[i] = p[i];
    if (n >= (int)p.size()) q.pop_front();   // a header-only read (4 bytes) leaves the packet waiting
    return out;
  }
};

static bool busDown = false;              // SDA / SCL contact open: nothing answers
static uint8_t muxReg = 0;
static SimImu sim;

uint8_t TwoWire::endTransmission() {
  if (busDown) return 2;
  if (txAddr == 0x70) { if (!tx.empty()) muxReg = tx[0]; return 0; }
  if (txAddr == 0x4A && (muxReg & 1) && !sim.hung) { sim.write(tx); return 0; }
  return 2;
}
uint8_t TwoWire::requestFrom(uint8_t addr, uint8_t n) {
  rx.clear(); rp = 0;
  fakeNowUs += 30 * (n + 1);              // the transfer takes time
  if (busDown) return 0;
  if (addr == 0x70) { rx.assign(1, muxReg); return 1; }
  if (addr == 0x4A && (muxReg & 1) && !sim.hung) { rx = sim.read(n); return n; }
  return 0;
}
void digitalWrite(int pin, int level) {
  if (pin >= 0 && pin < 64) {
    if (pinLevel[pin] == HIGH && level == LOW) { rstPulses++; if (pin == rstPinNo && imuOnRst) { imuOnRst->powerDip(); imuOnRst->cause = 4; } }
    pinLevel[pin] = level;
  }
}

static TwoWire wire;
static std::string events;
static void onState(Bno085& m) {
  char b[120];
  static const char* const rb[] = {"none", "self", "host", "unknown"};
  if (!strcmp(m.reason, "lost")) snprintf(b, sizeof b, "lost:%s ", m.lostWhy);
  else if (!strcmp(m.reason, "ok") && m.cameBack) snprintf(b, sizeof b, "ok:kept=%d,reset=%s ", m.headingKept, rb[m.resetBy & 3]);
  else snprintf(b, sizeof b, "%s ", m.reason);
  events += b;
}

static int causes = 0;
static void onCause(Bno085&) { causes++; }

static int fails = 0;
static void check(bool ok, const char* what) { printf("%s  %s\n", ok ? "ok  " : "FAIL", what); if (!ok) fails++; }
static void run(Bno085& m, uint32_t us) { for (uint32_t t = 0; t < us; t += 100) { fakeNowUs += 100; m.step(micros()); } }
static bool has(const char* s) { return events.find(s) != std::string::npos; }

// one scenario on a fresh bus + IMU; rst = the IMU's RST wire (pin 5) is connected
struct World {
  I2cBus bus{&wire, "A", {}, 400000, 100000};
  Bno085 imu;
  explicit World(bool rst = false) : imu("T1", &bus, 0, -1, rst ? 5 : -1) {
    fakeNowUs += 5000000; busDown = false; muxReg = 0; sim = SimImu(); sim.restart(); sim.epoch = 0; rstPulses = 0; events.clear();
    for (int& l : pinLevel) l = HIGH;
    imuOnRst = rst ? &sim : nullptr; rstPinNo = rst ? 5 : -1;
    bus.mux.w = &wire; bus.mux.begin();
    Bno085::resumeFirst = true; Bno085::reportUs = 10000; Bno085::onState = onState; Bno085::onCause = onCause; causes = 0;
    imu.begin(micros(), 1000);
    run(imu, 1000000);
  }
  int epoch0() { events.clear(); rstPulses = 0; return sim.epoch; }
};

int main() {
  { World w;                                                                    // S0 start-up
    check(w.imu.ok() && sim.hostResets == 1 && has("ok"), "S0 starts: one reset by the board, then running");
    check(!w.imu.cameBack, "S0 the first 'ok' is not reported as a come-back"); }

  { World w; int e = w.epoch0(); int hr = sim.hostResets, sf = sim.setFeatures;      // S1 contact open 30 ms
    busDown = true; run(w.imu, 30000); busDown = false; run(w.imu, 500000);
    check(has("lost:i2c ") && has("ok:kept=1,reset=none "), "S1 30 ms without I2C: lost (i2c), back with the heading kept");
    check(sim.epoch == e && sim.hostResets == hr && sim.setFeatures == sf, "S1 the IMU was not reset and not configured again");
    check(w.imu.ok() && w.imu.q[1] == e / 16384.0f, "S1 it reports with the same heading (same epoch)");
    check(w.imu.keptCount == 1 && w.imu.lostI2c == 1 && w.imu.downMs < 200, "S1 counters; back in under 200 ms"); }

  { World w; int e = w.epoch0(); int hr = sim.hostResets;                          // S2 contact open 3 s (mux unreachable too)
    busDown = true; run(w.imu, 3000000); busDown = false; run(w.imu, 1500000);
    check(has("lost:i2c ") && has("nomux ") && has("ok:kept=1,reset=none "), "S2 3 s without I2C (mux gone too): still back with the heading kept");
    check(sim.epoch == e && sim.hostResets == hr, "S2 the IMU was not reset"); }

  { World w; int e = w.epoch0(); int hr = sim.hostResets;                          // S3 power dipped during the outage
    busDown = true; run(w.imu, 20000); sim.powerDip(); run(w.imu, 200000); busDown = false; run(w.imu, 1500000);
    check(has("lost:i2c ") && has("ok:kept=0,reset=self "), "S3 the IMU lost power meanwhile: back, heading NOT kept, reset=self");
    check(sim.epoch == e + 1 && sim.hostResets == hr, "S3 no second reset by the board on top"); }

  { World w; int e = w.epoch0(); int hr = sim.hostResets;                          // S4 restarted unseen (its start-up messages lost)
    busDown = true; run(w.imu, 20000); sim.powerDip(); sim.q.clear(); run(w.imu, 100000); busDown = false; run(w.imu, 1500000);
    check(has("ok:kept=0,reset=unknown "), "S4 restarted without its reset message being seen: heading NOT claimed kept (reset=unknown)");
    check(sim.epoch == e + 1 && sim.hostResets == hr && w.imu.ok(), "S4 Set Feature alone brought it back"); }

  { World w; int e = w.epoch0(); int hr = sim.hostResets;                          // S5 the chip resets itself, bus fine
    sim.powerDip(); run(w.imu, 1500000);
    check(has("lost:selfreset ") && has("ok:kept=0,reset=self "), "S5 the IMU restarted by itself: lost (selfreset), reset=self");
    check(sim.epoch == e + 1 && sim.hostResets == hr && w.imu.lostSelf == 1, "S5 no reset by the board"); }

  { World w; w.epoch0(); int hr = sim.hostResets;                                  // S6 it answers but stops reporting
    sim.enabled = false; run(w.imu, 2000000);
    check(has("lost:silent ") && has("ok:kept=0,reset=unknown "), "S6 silent: Set Feature again, heading not claimed kept");
    check(sim.hostResets == hr && w.imu.lostSilent == 1, "S6 no reset needed"); }

  { World w; w.epoch0(); int hr = sim.hostResets;                                  // S7 silent and Set Feature does not help
    sim.enabled = false; sim.interval = 0;
    // the chip ignores Set Feature until it is reset: emulate by switching it off again after every Set Feature
    for (int i = 0; i < 40000; i++) { fakeNowUs += 100; if (sim.hostResets == hr) sim.enabled = false; w.imu.step(micros()); }
    check(sim.hostResets == hr + 1 && w.imu.ok() && has("ok:kept=0,reset=host "), "S7 silent and deaf to Set Feature: reset by the board, as before"); }

  { World w; int e = w.epoch0(); int hr = sim.hostResets;                          // S8 no answer for 10 s (mux fine), no RST wire
    sim.hung = true; run(w.imu, 10000000);
    check(has("lost:i2c ") && has("noimu ") && !w.imu.ok() && w.imu.holding(), "S8 IMU silent on the bus for 10 s: lost, 'noimu', still not reset");
    sim.hung = false; run(w.imu, 1000000);
    check(w.imu.ok() && sim.hostResets == hr && sim.epoch == e && has("ok:kept=1,reset=none "), "S8 answers again after 10 s: no reset, heading kept (2.6)"); }

  { World w; w.epoch0(); int hr = sim.hostResets;                                  // S8b no answer for longer than holdUs
    sim.hung = true; run(w.imu, 35000000);
    check(!w.imu.ok() && !w.imu.holding(), "S8b silent on the bus for 35 s: given up looking without a reset");
    sim.hung = false; run(w.imu, 3000000);
    check(w.imu.ok() && sim.hostResets == hr + 1 && has("ok:kept=0,reset=host "), "S8b answers again after that: reset by the board"); }

  { World w(true); int e = w.epoch0();                                             // S9 RST wired: a glitch must not pulse it
    busDown = true; run(w.imu, 30000); busDown = false; run(w.imu, 500000);
    check(rstPulses == 0 && sim.epoch == e && has("ok:kept=1,reset=none "), "S9 RST wired, 30 ms glitch: no RST pulse, heading kept"); }

  { World w(true); int e = w.epoch0();                                             // S10 RST wired, hung: pulsed only after holdUs
    sim.hung = true; run(w.imu, 25000000);
    check(rstPulses == 0 && sim.epoch == e, "S10 RST wired, no answer for 25 s: no RST pulse yet (2.6)");
    run(w.imu, 10000000);
    check(rstPulses >= 1 && w.imu.ok() && sim.epoch > e && has("ok:kept=0,reset=host "), "S10 after 30 s: pulsed, runs again"); }

  { World w; int e = w.epoch0(); int hr = sim.hostResets;                          // S11 firmware 2.3 behaviour
    Bno085::resumeFirst = false;
    busDown = true; run(w.imu, 30000); busDown = false; run(w.imu, 1500000);
    check(sim.hostResets == hr + 1 && sim.epoch == e + 1 && has("ok:kept=0,reset=host "), "S11 resumeFirst off: every loss is a reset (2.3)");
    Bno085::resumeFirst = true; }

  { World w; int e = w.epoch0(); int hr = sim.hostResets;                          // S12 'r' / restart(): a real restart
    w.imu.restart(micros()); run(w.imu, 1500000);
    check(sim.hostResets == hr + 1 && sim.epoch == e + 1 && has("starting ") && !w.imu.cameBack, "S12 restart() resets it; plain 'ok'"); }

  { World w; int e = w.epoch0(); int hr = sim.hostResets;                          // S13 bus recovery during the outage keeps the try
    busDown = true; run(w.imu, 500000); w.imu.restart(micros(), true); run(w.imu, 500000); busDown = false; run(w.imu, 1500000);
    check(sim.hostResets == hr && sim.epoch == e && has("ok:kept=1,reset=none ") && !has("starting "), "S13 restart(keepResume) (bus recovery / mux reset): still no reset"); }

  { World w; int e = w.epoch0();                                                   // S14 a flickering contact: glitch after glitch
    for (int k = 0; k < 20; k++) { busDown = true; run(w.imu, 15000); busDown = false; run(w.imu, 40000); }
    run(w.imu, 1500000);
    check(w.imu.ok() && sim.epoch == e, "S14 20 glitches of 15 ms, 40 ms apart: never reset"); }

  { World w; int e = w.epoch0(); int hr = sim.hostResets;                          // S15 the contact comes and goes after Set Feature
    sim.enabled = false; run(w.imu, 450000);                                       // silent -> Set Feature sent again
    for (int k = 0; k < 10; k++) { busDown = true; run(w.imu, 60000); busDown = false; run(w.imu, 20000); }
    run(w.imu, 1500000);
    check(w.imu.ok() && sim.hostResets == hr && sim.epoch == e, "S15 I2C errors while it is being set up again: still no reset"); }

  { World w; int e = w.epoch0(); int hr = sim.hostResets;                          // S16 the Teensy restarts, the IMU ran on
    Bno085 again("T1", &w.bus, 0); w.bus.mux.begin();
    again.begin(micros(), 1000); run(again, 1000000);
    check(again.ok() && sim.hostResets == hr && sim.epoch == e, "S16 Teensy restart, IMU still running: taken over without a reset");
    check(again.bootKept && again.headingKept && has("ok:kept=1,reset=none "), "S16 reported as kept (boot)");
    check(again.q[1] == e / 16384.0f, "S16 same heading (same epoch)"); }

  { World w; int e = w.epoch0(); int hr = sim.hostResets;                          // S17 Teensy and IMU both restarted
    sim.powerDip();
    Bno085 again("T1", &w.bus, 0); w.bus.mux.begin();
    again.begin(micros(), 1000); run(again, 1500000);
    check(again.ok() && sim.hostResets == hr + 1 && sim.epoch == e + 2 && !again.bootKept && !again.cameBack, "S17 Teensy restart, IMU restarted too: started the usual way, plain 'ok'"); }

  { World w; w.epoch0(); int hr = sim.hostResets;                                  // S18 Teensy restart, IMU answers but is silent
    sim.enabled = false; sim.q.clear();
    Bno085 again("T1", &w.bus, 0); w.bus.mux.begin();
    again.begin(micros(), 1000); run(again, 1500000);
    check(again.ok() && sim.hostResets == hr + 1 && !again.bootKept, "S18 Teensy restart, IMU silent: reset and set up as before"); }

  { World w; int e = w.epoch0(); int hr = sim.hostResets;                          // S19 after a bus power cycle: no look, straight reset
    Bno085 again("T1", &w.bus, 0); w.bus.mux.begin();
    again.begin(micros(), 1000, false); run(again, 1000000);
    check(again.ok() && sim.hostResets == hr + 1 && sim.epoch == e + 1 && !again.bootKept, "S19 begin(look=false): reset as before"); }

  { World w; int e = w.epoch0(); int hr = sim.hostResets;                          // S20 mux unreachable for 60 s
    busDown = true; run(w.imu, 60000000);
    check(w.imu.holding(), "S20 bus gone for 60 s: the IMU is still waiting un-reset");
    busDown = false; run(w.imu, 1000000);
    check(w.imu.ok() && sim.hostResets == hr && sim.epoch == e && has("ok:kept=1,reset=none "), "S20 bus back: heading kept"); }

  // ---- firmware 2.7 fault logging: where the fault was, and the IMU's own reset cause ----
  { World w;                                                                    // D1 first start: the cause is asked once
    check(sim.pidAsks == 1 && w.imu.resetCause == 2 && causes == 1, "D1 after start-up the IMU says why it started (2 = reset command)");
    check(w.imu.swMajor == 3 && w.imu.swMinor == 2 && w.imu.swPatch == 13, "D1 its software version is read too"); }

  { World w; w.epoch0(); int asks = sim.pidAsks;                                // D2 power dip, bus fine
    sim.powerDip(); run(w.imu, 1500000);
    check(has("ok:kept=0,reset=self ") && w.imu.resetCause == 1 && sim.pidAsks == asks + 1, "D2 restarted by itself: cause 1 = power-on reset");
    check(w.imu.muxMiss == 0 && w.imu.imuMiss == 0, "D2 no failed looks (the bus never failed)"); }

  { World w; w.epoch0(); int asks = sim.pidAsks;                                // D3 whole bus gone (Teensy-mux cable)
    busDown = true; run(w.imu, 3000000); busDown = false; run(w.imu, 1500000);
    check(has("ok:kept=1,reset=none ") && w.imu.muxMiss >= 5 && w.imu.imuMiss == 0,
          "D3 3 s without the bus: counted as 'mux did not answer', not as 'IMU did not answer'");
    check(sim.pidAsks == asks && w.imu.resetCause == 2, "D3 heading kept: no new Product ID request"); }

  { World w; w.epoch0();                                                        // D4 only the IMU gone (mux-IMU cable)
    sim.hung = true; run(w.imu, 3000000); sim.hung = false; run(w.imu, 1000000);
    check(has("ok:kept=1,reset=none ") && w.imu.imuMiss >= 5 && w.imu.muxMiss == 0,
          "D4 3 s with the mux answering but not the IMU: counted as 'IMU did not answer'"); }

  { World w(true); w.epoch0();                                                  // D5 reset through the RST wire
    sim.hung = true; run(w.imu, 32000000); sim.hung = false; run(w.imu, 3000000);
    // the firmware sends the reset command after every RST pulse too, so the IMU's last start is the command (2)
    check(w.imu.ok() && has("ok:kept=0,reset=host ") && w.imu.resetCause == 2, "D5 reset by the board after 30 s: cause 2 = the reset command"); }

  { World w; w.epoch0();                                                        // D6 counters start again at every loss
    busDown = true; run(w.imu, 1000000); busDown = false; run(w.imu, 1000000);
    sim.hung = true; run(w.imu, 1000000); sim.hung = false; run(w.imu, 1000000);
    check(w.imu.muxMiss == 0 && w.imu.imuMiss >= 2, "D6 the second loss counts only its own looks"); }

  printf(fails ? "%d FAILED\n" : "all passed\n", fails);
  return fails ? 1 : 0;
}
