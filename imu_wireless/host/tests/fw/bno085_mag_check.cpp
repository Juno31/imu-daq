// Firmware 2.5, bno085.cpp on the PC (g++) against a simulated I2C bus: the magnetometer comparison ("#V").
// Run by host/tests/test_fw_bno085_mag.py. What is checked: with Bno085::magUs > 0 the IMU is asked for the rotation
// vector (0x05) and the magnetic field (0x03) at that interval, both are read whether they come in a packet of their own
// or in the same packet as the game rotation vector, the game rotation vector stays untouched, switching on / off does
// not reset the IMU (its game rotation vector heading survives), and off really switches the two reports off.
#include <Arduino.h>
#include <Wire.h>
#include <deque>
#include <map>
#include "bno085.h"

uint32_t fakeNowUs = 1000;
int rstPulses = 0;
void digitalWrite(int, int) {}

struct SimImu {
  std::map<uint8_t, uint32_t> iv, last;   // report id -> interval, time of its last report
  int hostResets = 0, n = 0;
  std::deque<std::vector<uint8_t>> q;
  void restart() { iv.clear(); q.clear(); q.push_back({8, 0, 0, 0, 0, 1, 2, 3}); q.push_back({5, 0, 1, 0, 1}); }
  void write(const std::vector<uint8_t>& p) {
    if (p.size() < 5) return;
    if (p[2] == 1 && p[4] == 1) { hostResets++; restart(); }
    if (p[2] == 2 && p[4] == 0xFD) { iv[p[5]] = p[9] | p[10] << 8 | p[11] << 16 | (uint32_t)p[12] << 24; last[p[5]] = fakeNowUs; }
  }
  static void put16(std::vector<uint8_t>& r, int v) { r.push_back(v & 0xFF); r.push_back((v >> 8) & 0xFF); }
  static void grv(std::vector<uint8_t>& r) { r.insert(r.end(), {0x08, 0, 3, 0}); put16(r, 100); put16(r, 200); put16(r, 300); put16(r, 16000); }
  static void rv(std::vector<uint8_t>& r) {                  // i j k real, accuracy estimate 0.25 rad (Q12), status 2
    r.insert(r.end(), {0x05, 0, 2, 0}); put16(r, -1000); put16(r, 2000); put16(r, -3000); put16(r, 15000); put16(r, 1024); }
  static void magf(std::vector<uint8_t>& r) { r.insert(r.end(), {0x03, 0, 1, 0}); put16(r, 320); put16(r, -160); put16(r, -640); }  // 20, -10, -40 uT, status 1
  bool due(uint8_t id) { return iv[id] && fakeNowUs - last[id] >= iv[id]; }
  void fill() {
    if (!q.empty() || !due(0x08)) return;
    last[0x08] = fakeNowUs;
    std::vector<uint8_t> r = {0, 0, 3, 0, 0xFB, 0, 0, 0, 0};
    grv(r);
    bool dr = due(0x05), dm = due(0x03);
    if (dr) last[0x05] = fakeNowUs;
    if (dm) last[0x03] = fakeNowUs;
    bool together = n++ % 2 == 0;                           // in turn: in the same packet as the GRV / a packet of their own
    if (together) { if (dr) rv(r); if (dm) magf(r); }
    r[0] = (uint8_t)r.size(); q.push_back(r);
    if (!together && (dr || dm)) {
      std::vector<uint8_t> s = {0, 0, 3, 0, 0xFB, 0, 0, 0, 0};
      if (dm) magf(s);
      if (dr) rv(s);
      s[0] = (uint8_t)s.size(); q.push_back(s);
    }
  }
  std::vector<uint8_t> read(int n_) {
    fill();
    std::vector<uint8_t> out(n_, 0);
    if (q.empty()) return out;
    auto& p = q.front();
    for (int i = 0; i < n_ && i < (int)p.size(); i++) out[i] = p[i];
    if (n_ >= (int)p.size()) q.pop_front();
    return out;
  }
};
static uint8_t muxReg = 0;
static SimImu sim;
uint8_t TwoWire::endTransmission() {
  if (txAddr == 0x70) { if (!tx.empty()) muxReg = tx[0]; return 0; }
  if (txAddr == 0x4A && (muxReg & 1)) { sim.write(tx); return 0; }
  return 2;
}
uint8_t TwoWire::requestFrom(uint8_t addr, uint8_t n) {
  rx.clear(); rp = 0; fakeNowUs += 30 * (n + 1);
  if (addr == 0x70) { rx.assign(1, muxReg); return 1; }
  if (addr == 0x4A && (muxReg & 1)) { rx = sim.read(n); return n; }
  return 0;
}

static TwoWire wire;
static int fails = 0;
static void check(bool ok, const char* what) { printf("%s  %s\n", ok ? "ok  " : "FAIL", what); if (!ok) fails++; }
static void run(Bno085& m, uint32_t us) { for (uint32_t t = 0; t < us; t += 100) { fakeNowUs += 100; m.step(micros()); } }

int main() {
  I2cBus bus{&wire, "A", {}, 400000, 100000};
  Bno085 imu("T1", &bus, 0);
  bus.mux.w = &wire; bus.mux.begin();
  Bno085::reportUs = 10000; Bno085::magUs = 0;
  sim.restart();
  imu.begin(micros(), 1000);
  run(imu, 1000000);
  check(imu.ok() && sim.hostResets == 1, "M0 starts with the magnetometer comparison off");
  check(sim.iv[0x08] == 10000 && sim.iv.count(0x05) && sim.iv[0x05] == 0 && sim.iv[0x03] == 0, "M0 rotation vector and field are asked for with interval 0 (off)");
  check(!imu.rvNew && !imu.magNew && imu.rvWin == 0, "M0 no rotation vector arrives");

  Bno085::magUs = 100000; imu.reconfigure();                                       // "#V1": 10 Hz
  uint32_t rep0 = imu.reports;
  run(imu, 2000000);
  check(sim.iv[0x05] == 100000 && sim.iv[0x03] == 100000 && sim.iv[0x08] == 10000, "M1 on: Set Feature 0x05 and 0x03 with 100 ms, game rotation vector unchanged");
  check(sim.hostResets == 1 && imu.ok(), "M1 switching it on did not reset the IMU");
  printf("      rotation vectors %u, field samples %u, game rotation vectors %u\n", (unsigned)imu.rvWin, (unsigned)imu.magWin, (unsigned)(imu.reports - rep0));
  uint32_t g = imu.reports - rep0;                           // (the simulated transfers take time too: count against the GRVs)
  check(imu.rvWin * 10 >= g * 85 / 100 && imu.rvWin * 10 <= g * 115 / 100 && imu.magWin == imu.rvWin,
        "M1 one rotation vector and one field sample per 10 game rotation vectors (in a shared and in an own packet)");
  check(imu.reports - rep0 >= 190, "M1 the game rotation vector keeps its rate");
  check(imu.qm[0] == 15000 && imu.qm[1] == -1000 && imu.qm[2] == 2000 && imu.qm[3] == -3000, "M1 rotation vector stored as w x y z (Q14)");
  check(imu.rvErr == 1024 && imu.rvAcc == 2, "M1 accuracy estimate (Q12 rad) and rotation vector status");
  check(imu.mag[0] == 320 && imu.mag[1] == -160 && imu.mag[2] == -640 && imu.magAcc == 1, "M1 magnetic field (Q4 uT) and magnetometer status");
  check(imu.q[0] == 16000 / 16384.0f && imu.q[1] == 100 / 16384.0f && imu.accuracy == 3, "M1 the frame quaternion is still the game rotation vector");

  Bno085::magUs = 0; imu.reconfigure();                                            // "#V0"
  run(imu, 200000);
  imu.rvWin = imu.magWin = 0; imu.rvNew = imu.magNew = false;
  run(imu, 1000000);
  check(sim.iv[0x05] == 0 && sim.iv[0x03] == 0 && imu.rvWin == 0 && !imu.rvNew && !imu.magNew, "M2 off: both reports stop");
  check(sim.hostResets == 1 && imu.ok(), "M2 switching it off did not reset the IMU");

  Bno085::magUs = 20000;                                                           // on, then the IMU restarts: set up again with it
  imu.restart(micros()); run(imu, 1500000);
  check(sim.hostResets == 2 && imu.ok() && sim.iv[0x05] == 20000 && sim.iv[0x03] == 20000, "M3 after an IMU restart the rotation vector is asked for again");
  printf(fails ? "%d FAILED\n" : "all passed\n", fails);
  return fails ? 1 : 0;
}
