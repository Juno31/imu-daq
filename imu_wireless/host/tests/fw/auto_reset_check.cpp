// Firmware 2.6: the automatic bus-level resets (serviceAutoReset() in teensy_imu_wifi.ino) on the PC. The test
// (test_fw_auto_reset.py) cuts the function and its settings out of the sketch into auto_reset_excerpt.h; everything it
// calls is a stand-in here that only counts. What is checked: the gentlest step first, a mux reset only for a mux that
// does not answer, and a power cycle (every IMU on the bus loses its heading) only when nothing else is left.
#include <cstdio>
#include <cstdint>
#include <cstdarg>
#include <cstring>

static uint32_t nowMs = 100000;
uint32_t millis() { return nowMs; }
void say(const char* f, ...) { (void)f; }

struct Mux { bool answers = true; bool present() { return answers; } };
struct I2cBus { const char* name; Mux mux; };
struct Imu { I2cBus* bus; bool running = false, hold = false; bool ok() const { return running; } bool holding() const { return hold; } };
I2cBus busA{"A"}, busB{"B"};
I2cBus* const BUSES[2] = {&busA, &busB};
Imu imus[] = {{&busA}, {&busA}, {&busA}, {&busB}, {&busB}, {&busB}};
const int NIMU = 6;
const int8_t MUX_RST[2] = {20, 21}, BUS_PWR[2] = {22, 23};
struct BusPower { uint8_t st = 0; } bpwr[2];
bool autoReset = true, recording = false; const bool dumping = false;
uint32_t bootMs = 0;
#define AUTO_RESET_REC 0

static int recovers[2], muxResets[2], pwrCycles[2], recoverResult[2];
static uint32_t firstPwrMs[2], lastPwrAt[2];
int busRecover(int k, const char*, bool = false) { recovers[k]++; return recoverResult[k]; }
bool muxReset(int k, const char*) { muxResets[k]++; return true; }
bool powerCycle(int k, const char*) { if (!pwrCycles[k]) firstPwrMs[k] = nowMs; lastPwrAt[k] = nowMs; pwrCycles[k]++; return true; }

#include "auto_reset_excerpt.h"

static int fails = 0;
static void check(bool ok, const char* what) { printf("%s  %s\n", ok ? "ok  " : "FAIL", what); if (!ok) fails++; }
static uint32_t t0;
static void fresh(bool running, bool hold, bool muxAnswers, int recRes) {
  nowMs += 5000000;
  for (int k = 0; k < 2; k++) { autoBus[k] = AutoBus(); recovers[k] = muxResets[k] = pwrCycles[k] = 0; recoverResult[k] = 0; firstPwrMs[k] = 0; }
  for (auto& m : imus) { m.running = true; m.hold = false; }
  for (int i = 0; i < 3; i++) { imus[i].running = running; imus[i].hold = hold; }      // bus A is the one under test
  busA.mux.answers = muxAnswers; busB.mux.answers = true; recoverResult[0] = recRes;
  recording = false; autoReset = true;
  t0 = nowMs;
}
static void run(uint32_t s) { for (uint32_t i = 0; i < s; i++) { nowMs += 1000; serviceAutoReset(); } }
static uint32_t at(uint32_t t) { return (t - t0) / 1000; }

int main() {
  fresh(false, true, false, 0);                                   // A1 the bus cable is open: nothing answers, lines free
  run(4); check(recovers[0] == 1 && !muxResets[0], "A1 open bus: first a bus recovery (after 2 s)");
  run(286);
  check(recovers[0] > 40, "A1 bus recovery repeated every 5 s");
  check(muxResets[0] == 3, "A1 the silent mux was reset 3 times in all");
  check(pwrCycles[0] == 0, "A1 IMUs still un-reset behind it: no power cycle in the first 290 s");
  run(20); check(pwrCycles[0] == 1 && at(firstPwrMs[0]) >= 300, "A1 last resort: one power cycle after 5 min");
  check(recovers[1] == 0 && muxResets[1] == 0 && pwrCycles[1] == 0, "A1 the other bus is left alone");

  fresh(false, true, false, 1);                                   // A2 SDA held low, the recoveries do not free it
  run(58); check(pwrCycles[0] == 0 && muxResets[0] == 0 && recovers[0] >= 10, "A2 stuck bus: only bus recoveries for 60 s, no mux reset");
  run(6); check(pwrCycles[0] == 1, "A2 still stuck after 60 s: power cycle");

  fresh(false, false, true, 0);                                   // A3 mux fine, every IMU reset already and not starting
  run(58); check(pwrCycles[0] == 0 && muxResets[0] == 0, "A3 mux answers: never reset; no power cycle before 60 s");
  run(6); check(pwrCycles[0] == 1, "A3 no heading left to lose: power cycle after 60 s");
  run(110); check(pwrCycles[0] == 1, "A3 the 2nd not within 2 min of the 1st");
  run(20); check(pwrCycles[0] == 2, "A3 2nd power cycle 2 min after the 1st");
  run(215); check(pwrCycles[0] == 2, "A3 the 3rd not within 4 min of the 2nd");
  run(30); check(pwrCycles[0] == 3, "A3 3rd power cycle");
  run(2000); check(pwrCycles[0] == 3 && autoBus[0].gaveUp, "A3 then the bus is left alone");
  imus[0].running = true; run(2); imus[0].running = false; run(70);
  check(pwrCycles[0] == 4, "A3 an IMU ran in between: the count starts again");

  fresh(false, true, true, 0);                                    // A4 mux fine, IMUs absent but un-reset (their own 30 s hold)
  run(120); check(pwrCycles[0] == 0 && muxResets[0] == 0, "A4 IMUs still waiting un-reset: no mux reset, no power cycle");

  fresh(false, false, false, 0); recording = true;                // A5 while recording
  run(600); check(recovers[0] > 100 && muxResets[0] == 0 && pwrCycles[0] == 0, "A5 recording: bus recovery only");

  fresh(false, false, false, 0); autoReset = false;               // A6 automatic resets switched off
  run(600); check(recovers[0] == 0 && muxResets[0] == 0 && pwrCycles[0] == 0, "A6 #A0: nothing automatic");

  fresh(true, false, true, 0);                                    // A7 one IMU of the bus runs
  imus[1].running = false; imus[2].running = false; run(600);
  check(recovers[0] == 0 && muxResets[0] == 0 && pwrCycles[0] == 0, "A7 one IMU of the bus still runs: no bus-level step at all");

  printf(fails ? "%d FAILED\n" : "all passed\n", fails);
  return fails ? 1 : 0;
}
