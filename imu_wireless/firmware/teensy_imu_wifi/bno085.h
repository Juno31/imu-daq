// Adafruit BNO085 (product 4754) over I2C behind a PCA9546A channel: SHTP transport + game rotation vector.
//
// Each IMU runs its own small state machine, one short I2C transaction per step, so a missing or stuck IMU never holds
// up the others:
//   START   (after a failure, with the RST pin wired: pulse RST first and wait 150 ms - frees an IMU that no longer
//           answers at all) switch the mux channel (read back), find the IMU at 0x4A or 0x4B, soft-reset it over SHTP
//   BOOT    read away its start-up messages until "reset complete" (it needs ~100 ms before it answers)
//   CONFIG  send Set Feature: game rotation vector every REPORT_US
//   WAIT    until the first quaternion arrives (else configure again, then reset again)
//   RUN     poll when the next report is due; a reset of the IMU itself, too many I2C errors, or no report for
//           LOST_US sends it back to START. Failed starts are retried every second, forever.
// LOST WITHOUT A RESET (firmware 2.4): the game rotation vector's heading is set when the BNO085 starts, so every reset
// costs the heading. An IMU lost through I2C errors (a cable contact that opens for a few ms) is usually still running:
// it is first looked for again WITHOUT a reset. Reports that come by themselves prove it never restarted (a restarted
// BNO085 sends nothing until it gets Set Feature): it goes on with its heading ("kept=1"). Only when none come is
// Set Feature sent again, and only when that fails too is it reset as before. Every loss says why (lostWhy):
//   i2c        10 I2C transfers in a row failed (wiring / contact / bus)
//   silent     it answers but sent no report for LOST_US
//   selfreset  it sent its "reset complete" message by itself: the chip restarted (its supply dipped, or ESD)
// MAGNETOMETER (firmware 2.5, magUs > 0, command "#V"): next to the game rotation vector the BNO085 also sends its
// rotation vector (report 0x05: accelerometer + gyroscope + MAGNETOMETER, heading against magnetic north, so the same
// after every restart) and the calibrated magnetic field (0x03), every magUs. Both are only stored here (qm, rvErr,
// rvAcc, mag, magAcc); the game rotation vector stays the quaternion of the frames. This is for comparing the two
// indoors: steel and electronics bend the field, and then the rotation vector's heading is wrong by a different
// amount at every sensor.
// RESET ONLY AS THE LAST STEP (firmware 2.6). Nothing here resets an IMU whose heading may still be good until the
// gentler steps have had time:
//   - it does not answer at its address (its mux does): it is looked for every 0.2 s for holdUs (30 s) before the reset.
//     An open SDA / SCL contact looks exactly like this and the chip keeps running behind it; a chip that lost its
//     supply instead announces its restart itself when it is back, so waiting costs nothing in that case either.
//   - its mux does not answer: the bus is the problem, the IMU is never reset for that, however long it lasts.
//   - it answers but sends no reports: Set Feature is sent up to 3 times (0.3 s apart) before the reset.
//   - I2C errors while it is being looked for: looked for again (until holdUs after the loss), no reset.
// WHERE THE FAULT IS (firmware 2.7, logging only, nothing behaves differently): while an IMU is down it counts the
// looks at which its mux did not answer (muxMiss: the cable / power from the Teensy to the mux, or the mux), the looks
// at which the mux answered but the IMU did not (imuMiss: the mux-to-IMU cable, or the IMU had no power) and the I2C
// errors (downErrs). After every start that was not a heading-kept come-back it asks the BNO085 why it last started:
// Product ID Request 0xF9 -> Product ID Response 0xF8, byte 1 = reset cause, 1 power-on reset (its supply dropped and
// came back), 2 internal system reset (e.g. the reset command), 3 watchdog, 4 external reset (RST pin), 5 other
// (SH-2 Reference Manual 1000-3625 v1.2, 6.3.1 / 6.3.2; SH-2 control channel = SHTP channel 2).
// AT POWER-UP OF THE TEENSY (begin) every IMU is first looked for the same way: a BNO085 that kept its supply while
// the Teensy restarted (watchdog, "#T", upload, a dip that only the Teensy felt) is still sending its reports and is
// taken over as it is - same heading ("kept=1 ... boot=1"). One that shows its reset message or sends nothing within
// 0.3 s is reset and set up as before.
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
  const char* reason = "starting";      // for the PC: ok / nomux / noimu / nostart / lost / starting / reset
  float q[4] = {1, 0, 0, 0};
  uint8_t accuracy = 0;                 // status bits of the last report (0 unreliable .. 3 high)
  bool fresh = false;                   // a new quaternion since the last frame
  int16_t acc[3] = {0, 0, 0};           // accelerometer, Q8 m/s^2 (with 'extras' on)
  int16_t gyr[3] = {0, 0, 0};           // calibrated gyroscope, Q9 rad/s
  bool accNew = false, gyrNew = false;
  int16_t qm[4] = {16384, 0, 0, 0};     // rotation vector (with magnetometer) w x y z, Q14 (with magUs > 0)
  int16_t rvErr = 0;                    // its accuracy estimate from the BNO085, Q12 rad
  uint8_t rvAcc = 0;                    // its status bits (0 unreliable .. 3 high)
  int16_t mag[3] = {0, 0, 0};           // calibrated magnetic field, Q4 uT
  uint8_t magAcc = 0;                   // magnetometer calibration status (0 unreliable .. 3 high)
  bool rvNew = false, magNew = false;
  uint32_t rvWin = 0, magWin = 0;       // reports since the last "@stat"
  uint32_t lastRepUs = 0;
  uint32_t reports = 0, reportsWin = 0, errors = 0, resets = 0, polls = 0, emptyPolls = 0, starts = 0, pulses = 0;
  // why it last left RUN, and how it came back (for the "@pod" lines and 's')
  const char* lostWhy = "-";            // i2c / silent / selfreset
  enum ResetBy : uint8_t { RST_NONE, RST_SELF, RST_HOST, RST_UNKNOWN };
  uint8_t resetBy = RST_HOST;           // how it was reset before the "ok" now reported: not at all / by itself / by us /
                                        // unknown (it needed Set Feature again, so it may have restarted unseen)
  bool headingKept = false;             // it came back without any reset: same heading as before
  bool cameBack = false;                // the "ok" now reported follows a loss (kept / reset / down_ms are valid)
  uint32_t downMs = 0;                  // how long it was not running
  uint32_t lostI2c = 0, lostSilent = 0, lostSelf = 0, keptCount = 0;
  static bool resumeFirst;              // look for a lost IMU without resetting it first (2.4; 0 = always reset, as 2.3)
  static uint32_t holdUs;               // an IMU that does not answer (its mux does) is reset only after this long (2.6)
  bool bootKept = false;                // the "ok" now reported: taken over still running after a Teensy restart
  // where the fault was (2.7): since the last loss, looks at which the mux did not answer / the mux answered but the
  // IMU did not, and I2C errors. Valid in the come-back "ok" (cameBack).
  uint16_t muxMiss = 0, imuMiss = 0;
  uint32_t downErrs = 0;
  // the BNO085's own answer to "why did you last start" (SH-2 Product ID Response, 2.7): 0xFF = not known yet
  uint8_t resetCause = 0xFF, swMajor = 0, swMinor = 0;
  uint16_t swPatch = 0;
  static void (*onCause)(Bno085&);      // called when its reset cause arrives (the .ino prints "@imuid ...")
  // its heading may still be the old one: lost (or just powered up) and not reset since. Bus-level resets wait for it.
  bool holding() const { return (resume || resuming) && rstNow == RST_NONE; }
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
  static bool extras;                   // also stream accelerometer + gyroscope (every recording; six-face jig calibration)
  static uint32_t extrasUs;             // their report interval, us (EXTRAS_US in the .ino; 20000 = 50 Hz)
  static uint32_t magUs;                // rotation vector + magnetic field report interval, us; 0 = off ("#V")
  static void (*onState)(Bno085&);      // called when reason changes (the .ino prints "@pod ...")

  // look = first see whether it is still running from before (Teensy restart); false after its bus was power-cycled
  void begin(uint32_t now, uint32_t firstDelayUs, bool look = true);
  // start again from the beginning. keepResume: an IMU waiting to be looked for without a reset stays that way
  // (bus recovery / mux reset: the bus was the problem, the IMU may never have stopped)
  void restart(uint32_t now, bool keepResume = false) {
    if (keepResume && resuming) resume = true;                 // interrupted while looking: look again
    if (!keepResume) { resume = false; adopt = false; }
    resuming = false;
    if (!resume) setReason("starting", false);
    phase = RETRY; pending = 0; nextUs = now;
  }
  // hard reset through the RST wire (falls back to the soft reset when there is none); then started as usual
  void restartHard(uint32_t now) { restart(now); pulseFirst = rstPin >= 0; }
  // stop using this IMU (its bus is being power-cycled); start it again with begin() / restart()
  void halt(const char* why) { resume = false; resuming = false; adopt = false; setReason(why, false); phase = RETRY; pending = 0; nextUs = micros() + 3600000000UL; }
  bool hasRst() const { return rstPin >= 0; }
  void rstLevel(bool high) { if (rstPin >= 0) digitalWrite(rstPin, high ? HIGH : LOW); }
  void reconfigure() { cfgStep = 0; cfgPending = phase == RUN; }   // send the Set Feature commands again (extras / magnetometer changed)
  bool ok() const { return phase == RUN; }
  bool step(uint32_t now);              // at most one I2C transaction; true if it used the bus

private:
  uint32_t nextUs = 0, phaseUs = 0, quietUs = 0;
  uint16_t pending = 0;                 // packet length from the last header read: the packet is read next
  uint8_t seq[6] = {0, 0, 0, 0, 0, 0};  // SHTP sequence number per channel (host -> IMU)
  uint8_t errRun = 0, tries = 0, duds = 0;
  uint8_t cfgStep = 0;                  // which Set Feature command is next (GRV, accelerometer, gyroscope, RV, field)
  bool cfgPending = false;              // RUN: Set Feature commands still to send
  bool pidPending = false;              // RUN: Product ID Request still to send (2.7)
  bool pidWanted = false;               // ... sent: the next Product ID Response is its answer
  bool sendFeature(uint32_t now);
public:
  static const uint8_t NFEATURES = 5;   // Set Feature commands per configuration
private:
  bool resetSeen = false, gotAny = false;
  bool pulseFirst = false;              // START: pulse RST before looking for the IMU (it may not answer at all)
  bool justPulsed = false;              // ... and then it is already booting: no second reset
  bool resume = false;                  // lost while running: the next START looks for it without a reset
  bool resuming = false;                // ... and that attempt is under way (until it runs, or is reset after all)
  bool cfgSent = false;                 // Set Feature was sent since it was lost: the heading is no longer proven kept
  bool absent = false;                  // looked for without a reset and it did not answer (its mux did), since absentSinceUs
  uint32_t absentSinceUs = 0;
  bool adopt = false;                   // the look at power-up: is it still running from before the Teensy restarted?
  uint8_t rstNow = RST_NONE;            // resets since it was lost (becomes resetBy when it runs again)
  bool down = false;                    // it ran and was lost (downSinceUs)
  uint32_t downSinceUs = 0;
  void lost(const char* why, uint32_t now);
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
