#include "bno085.h"

uint32_t Bno085::reportUs = 9000;
uint32_t Bno085::gapUs = 200;
uint32_t Bno085::lostUs = 300000;
bool Bno085::extras = false;
bool Bno085::resumeFirst = true;
uint32_t Bno085::holdUs = 30000000;
uint32_t Bno085::extrasUs = 20000;
uint32_t Bno085::magUs = 0;
void (*Bno085::onState)(Bno085&) = nullptr;
void (*Bno085::onCause)(Bno085&) = nullptr;

static const uint8_t ADDRS[2] = {0x4A, 0x4B};     // Adafruit BNO085 default first, then the DI-bridged / SparkFun address
static const uint8_t SH2_PID_REQ = 0xF9;          // Product ID Request / Response (SH-2 6.3.1 / 6.3.2)
static const uint8_t SH2_PID_RSP = 0xF8;
static const uint8_t SH2_GRV = 0x08;              // game rotation vector (accelerometer + gyroscope, no magnetometer)
static const uint8_t SH2_ACC = 0x01;              // accelerometer (calibrated, with gravity), Q8 m/s^2
static const uint8_t SH2_GYR = 0x02;              // gyroscope (calibrated), Q9 rad/s
static const uint8_t SH2_MAG = 0x03;              // magnetic field (calibrated), Q4 uT
static const uint8_t SH2_RV = 0x05;               // rotation vector (accelerometer + gyroscope + magnetometer), Q14,
                                                  // then its accuracy estimate, Q12 rad
// length of each input report, by report id, so a packet with several kinds can be walked
static uint8_t reportLen(uint8_t id) {
  switch (id) {
    case 0x01: case 0x02: case 0x03: case 0x04: case 0x06: return 10;
    case 0x05: case 0x09: return 14;
    case 0x07: case 0x0F: return 16;
    case 0x08: return 12;
    default: return 0;
  }
}
static const uint16_t READ_MAX = 128;             // per I2C read (Teensy Wire buffer is 136)
static const uint32_t BOOT_WAIT_US = 150000;      // after a reset the BNO085 does not answer for ~100 ms
static const uint32_t BOOT_TIMEOUT_US = 1500000;
static const uint32_t WAIT_TIMEOUT_US = 300000;   // first report after Set Feature
static const uint32_t RESUME_WAIT_US = 300000;    // found again without a reset: its reports (every reportUs) must come by then
static const uint32_t RESUME_RETRY_US = 200000;   // a lost IMU is looked for without a reset this often
static const uint8_t RESUME_CFG_TRIES = 3;        // found but silent: Set Feature this many times before the reset
static const uint32_t RETRY_US = 1000000;         // a failed start is tried again after this

void Bno085::begin(uint32_t now, uint32_t firstDelayUs, bool look) {
  if (intPin >= 0) pinMode(intPin, INPUT_PULLUP);
  if (rstPin >= 0) { pinMode(rstPin, OUTPUT); digitalWrite(rstPin, HIGH); }
  phase = RETRY; nextUs = now + firstDelayUs;
  // still running from before the Teensy restarted? Look without a reset first (see bno085.h)
  adopt = resume = look && resumeFirst;
  resuming = false; absent = false; down = false; cfgSent = false; rstNow = RST_NONE; pulseFirst = false;
}

void Bno085::setReason(const char* r, bool force) {
  if (!force && !strcmp(r, reason)) return;     // every new reason once; repeated retries stay quiet
  reason = r;
  if (onState) onState(*this);
}

void Bno085::fail(const char* why, uint32_t now, uint32_t waitUs) {
  bool wasRunning = phase == RUN;
  static const char* const names[] = {"RETRY", "START", "BOOT", "CONFIG", "WAIT", "RUN"};
  failedIn = names[phase];
  phase = RETRY; pending = 0; duds = 0;
  nextUs = now + waitUs;
  // RST wired: the next try starts with a hard reset - but not while it is first looked for without one
  if (rstPin >= 0 && strcmp(why, "nomux") && !resume) pulseFirst = true;
  bus->mux.invalidate();
  setReason(why, wasRunning);
}

// It was running and is not any more (why: i2c / silent). The next START looks for it without a reset first.
void Bno085::lost(const char* why, uint32_t now) {
  lostWhy = why;
  if (!strcmp(why, "i2c")) lostI2c++; else lostSilent++;
  down = true; downSinceUs = now; muxMiss = imuMiss = 0; downErrs = 0;
  rstNow = RST_NONE; cfgSent = false; resuming = false; absent = false; adopt = false;
  resume = resumeFirst;
  fail("lost", now, 50000);
}

void Bno085::ioError(uint32_t now) {
  errors++; bus->errors++; errRun++;
  if (down) downErrs++;
  pending = 0;
  bus->mux.invalidate();                        // the next transaction selects and verifies the channel again
  nextUs = now + 1000;
  uint8_t limit = phase == BOOT ? 30 : 10;      // while booting the IMU may not answer for a while
  if (errRun >= limit) {
    errRun = 0;
    if (phase == RUN) { lost("i2c", now); return; }
    bool wasResuming = resuming;                  // the try without a reset was cut short by I2C errors: look again
    resuming = false;                             // soon - a flickering contact is no reason for a reset. Only when
    if (adopt) { adopt = false; wasResuming = false; }          // that has gone on for holdUs is it reset (at power-up:
    if (wasResuming && now - downSinceUs >= holdUs) wasResuming = false;   // at once, there is no heading known to keep)
    if (wasResuming) resume = true;
    fail(phase == BOOT || phase == WAIT || phase == CONFIG ? "nostart" : "noimu", now, wasResuming ? 50000 : RETRY_US);
  }
}

// ---------------- SHTP transport ----------------
bool Bno085::writePacket(uint8_t chan, const uint8_t* p, uint8_t n) {
  uint8_t len = n + 4;
  bus->w->beginTransmission(addr);
  bus->w->write(len); bus->w->write((uint8_t)0); bus->w->write(chan); bus->w->write(seq[chan]++);
  bus->w->write(p, n);
  bus->transfers++;
  return bus->w->endTransmission() == 0;
}

// 4-byte header: returns the packet length (0 = nothing waiting), or -1 on an I2C error / garbage
int Bno085::readHeader() {
  TwoWire* w = bus->w;
  bus->transfers++;
  w->requestFrom(addr, (uint8_t)4);
  if (w->available() < 4) { while (w->available()) w->read(); return -1; }
  uint8_t h0 = w->read(), h1 = w->read(); w->read(); w->read();
  uint16_t len = (uint16_t)(h0 | (h1 << 8)) & 0x7FFF;
  if (len == 0x7FFF || (len > 0 && len < 4) || len > 1024) return -1;   // 0xFF bytes = nobody drove the bus
  return len;
}

// The packet announced by the header (pending bytes, header included). Long packets come in pieces of READ_MAX, each
// piece with a new 4-byte header first. Returns the length, 0 = "not ready" (all-zero header), -1 = I2C error.
int Bno085::readPacket() {
  TwoWire* w = bus->w;
  int remaining = pending, got = 0;
  bool first = true;
  while (remaining > 0) {
    int want = first ? min(remaining, (int)READ_MAX) : min(remaining + 4, (int)READ_MAX);
    if (!first) delayMicroseconds(gapUs);
    bus->transfers++;
    w->requestFrom(addr, (uint8_t)want);
    if (w->available() < want) { while (w->available()) w->read(); return -1; }
    uint8_t h[4];
    for (int i = 0; i < 4; i++) h[i] = w->read();
    if (((h[0] | (h[1] << 8)) & 0x7FFF) == 0) { while (w->available()) w->read(); return first ? 0 : -1; }
    if (first) { memcpy(pkt, h, 4); got = 4; remaining -= want; }
    else remaining -= want - 4;
    for (int i = 4; i < want; i++) { uint8_t v = w->read(); if (got < (int)sizeof pkt) pkt[got] = v; got++; }
    first = false;
  }
  pktLen = min(got, (int)sizeof pkt);
  return pending;
}

// returns true when the packet held a new quaternion
bool Bno085::parse(uint32_t now) {
  if (pktLen < 5) return false;
  uint8_t chan = pkt[2];
  lastChan = chan; lastLen = pktLen > 255 ? 255 : pktLen;
  memcpy(lastHead, pkt, min((int)pktLen, (int)sizeof lastHead));
  if (phase == BOOT) bootPkts++;
  if (chan == 2 && pkt[4] == 0xFC && pkt[5] == SH2_GRV) sawFeature = true;   // Get Feature Response: GRV accepted
  if (chan == 0 || (chan == 1 && pkt[4] == 0x01)) {          // advertisement / "reset complete": the IMU (re)started
    resetSeen = true; sawReset = true;
    if (rstNow == RST_NONE) rstNow = RST_SELF;                 // a reset nobody asked for
    if (phase == RUN) {                                        // it reset by itself (brown-out, ESD): set it up again
      phase = BOOT; phaseUs = now; gotAny = true; quietUs = now;
      lostWhy = "selfreset"; lostSelf++;
      down = true; downSinceUs = now; muxMiss = imuMiss = 0; downErrs = 0; cfgSent = false; resume = false; resuming = false;
      setReason("lost", true);
    } else if (phase == WAIT && adopt) {                       // power-up look: it has restarted too. Start it the
      adopt = false; resuming = false; phase = RETRY;          // usual way (reset, start-up messages, Set Feature)
    } else if (phase == WAIT) {                                // a late start-up message: let it finish, then configure
      phase = BOOT; phaseUs = now; gotAny = true; quietUs = now;
      resuming = false;                                        // (found again without a reset: it had restarted after all)
    }
    return false;
  }
  if (chan == 2 && pktLen >= 6 && pkt[4] == SH2_PID_RSP && pidWanted) {   // why it last started (first record =
    pidWanted = false;                                         // the whole system; the others say 0, not applicable)
    resetCause = pkt[5];
    if (pktLen >= 8) { swMajor = pkt[6]; swMinor = pkt[7]; }
    if (pktLen >= 18) swPatch = (uint16_t)(pkt[16] | pkt[17] << 8);
    if (onCause) onCause(*this);
    return false;
  }
  if (chan != 3) return false;                                 // command responses: nothing needed
  bool got = false;
  for (int i = 4; i < pktLen;) {
    uint8_t id = pkt[i];
    if (id == 0xFB || id == 0xFA) { i += 5; continue; }        // base timestamp / timestamp rebase
    uint8_t rl = reportLen(id);
    if (!rl || i + rl > pktLen) break;
    if (id == SH2_ACC || id == SH2_GYR) {
      int16_t* d = id == SH2_ACC ? acc : gyr;
      for (int k = 0; k < 3; k++) d[k] = (int16_t)(pkt[i + 4 + 2 * k] | pkt[i + 5 + 2 * k] << 8);
      (id == SH2_ACC ? accNew : gyrNew) = true;
      i += rl; continue;
    }
    if (id == SH2_RV) {                                        // i j k real, accuracy estimate
      qm[1] = (int16_t)(pkt[i + 4] | pkt[i + 5] << 8); qm[2] = (int16_t)(pkt[i + 6] | pkt[i + 7] << 8);
      qm[3] = (int16_t)(pkt[i + 8] | pkt[i + 9] << 8); qm[0] = (int16_t)(pkt[i + 10] | pkt[i + 11] << 8);
      rvErr = (int16_t)(pkt[i + 12] | pkt[i + 13] << 8);
      rvAcc = pkt[i + 2] & 3;
      rvNew = true; rvWin++;
      i += rl; continue;
    }
    if (id == SH2_MAG) {
      for (int k = 0; k < 3; k++) mag[k] = (int16_t)(pkt[i + 4 + 2 * k] | pkt[i + 5 + 2 * k] << 8);
      magAcc = pkt[i + 2] & 3;
      magNew = true; magWin++;
      i += rl; continue;
    }
    if (id == SH2_GRV) {
      int16_t qi = (int16_t)(pkt[i + 4] | pkt[i + 5] << 8), qj = (int16_t)(pkt[i + 6] | pkt[i + 7] << 8);
      int16_t qk = (int16_t)(pkt[i + 8] | pkt[i + 9] << 8), qr = (int16_t)(pkt[i + 10] | pkt[i + 11] << 8);
      const float s = 1.0f / 16384.0f;                         // Q14
      q[0] = qr * s; q[1] = qi * s; q[2] = qj * s; q[3] = qk * s;
      accuracy = pkt[i + 2] & 3;
      reports++; reportsWin++;                                 // every report (a packet can hold several)
      got = true; i += 12; continue;
    }
    i += rl;                                                   // another report kind: skip it
  }
  if (got) {
    lastRepUs = now; fresh = true;
    if (phase != RUN) {                                        // reports flow: it runs, whatever stage it was in
      phase = RUN; errRun = 0;
      bool tookOver = adopt && resuming;                       // power-up look: it never stopped
      cameBack = down || tookOver;
      // heading kept = nothing reset it and its reports came without a new Set Feature (a restarted BNO085 is silent)
      headingKept = cameBack && rstNow == RST_NONE && !cfgSent;
      bootKept = tookOver && headingKept;
      if (tookOver) { cfgStep = 0; cfgPending = true; }        // its report rates may be another firmware's: set them
      resetBy = rstNow == RST_NONE && cfgSent ? RST_UNKNOWN : rstNow;
      if (headingKept) keptCount++;
      else { pidPending = true; pidWanted = false; resetCause = 0xFF; }   // a new start: ask the IMU why it started
      downMs = down ? (now - downSinceUs) / 1000 : 0;
      down = false; resuming = false; resume = false; adopt = false; absent = false; rstNow = RST_NONE; cfgSent = false;
      setReason("ok", true);
    }
  }
  return got;
}

// Set Feature number cfgStep: 0 game rotation vector (reportUs), 1 accelerometer, 2 gyroscope (extrasUs while extras
// are on, else interval 0 = off), 3 rotation vector, 4 magnetic field (magUs; 0 = off). Accelerometer + gyroscope at the quaternion rate tripled the reports to read and cut
// the quaternions to ~64 Hz with six IMUs (recordings of 2026-12-02); at 50 Hz there are half as many extra ones.
bool Bno085::sendFeature(uint32_t now) {
  static const uint8_t ids[NFEATURES] = {SH2_GRV, SH2_ACC, SH2_GYR, SH2_RV, SH2_MAG};
  uint32_t iv = cfgStep == 0 ? reportUs : cfgStep >= 3 ? magUs : extras ? extrasUs : 0;
  uint8_t p[17] = {0xFD, ids[cfgStep], 0, 0, 0,                // Set Feature: report id, flags, change sensitivity
                   (uint8_t)iv, (uint8_t)(iv >> 8), (uint8_t)(iv >> 16), (uint8_t)(iv >> 24),   // report interval, us
                   0, 0, 0, 0,                                 // batch interval
                   0, 0, 0, 0};                                // sensor-specific
  if (!writePacket(2, p, sizeof p)) { ioError(now); return false; }
  if (cfgStep == 0) cfgSent = true;                            // (the game rotation vector's Set Feature)
  cfgStep++;
  return true;
}

// a poll found nothing waiting
void Bno085::noData(uint32_t now) {
  emptyPolls++;
  switch (phase) {
    case BOOT:
      if ((resetSeen && now - quietUs > 20000) || (gotAny && now - quietUs > 80000)) {
        phase = CONFIG; tries = 0; cfgStep = 0; nextUs = now;  // start-up messages done
      } else if (now - phaseUs > BOOT_TIMEOUT_US) {
        fail("nostart", now, RETRY_US);              // answered the reset, never finished starting
      } else nextUs = now + 5000;
      break;
    case WAIT:
      if (now - phaseUs > (resuming && !cfgSent ? RESUME_WAIT_US : WAIT_TIMEOUT_US)) {
        if (adopt) { adopt = false; resuming = false; phase = RETRY; pending = 0; nextUs = now; }   // power-up look:
        else if (++tries < (resuming ? RESUME_CFG_TRIES + 1 : 3)) { phase = CONFIG; cfgStep = 0; nextUs = now; }   // silent = just powered up
        else if (resuming) { resuming = false; fail("nostart", now, 50000); }   // not without a reset: reset it now
        else fail("nostart", now, RETRY_US);
      } else nextUs = now + 1000;
      break;
    case RUN: {
      if (now - lastRepUs > lostUs) { lost("silent", now); break; }
      // after an accelerometer / gyroscope packet the next quaternion is still not due before 60 % of reportUs:
      // wait for that instead of polling every 600 us (each empty poll is a header read on a blocking bus)
      uint32_t due = lastRepUs + reportUs * 6 / 10;
      nextUs = (int32_t)(due - now) > 0 ? due : now + 600;   // else the report is due any moment
      break;
    }
    default: nextUs = now + 1000;
  }
}

bool Bno085::step(uint32_t now) {
  if ((int32_t)(now - nextUs) < 0) return false;
  TwoWire* w = bus->w;
  switch (phase) {
    case RETRY:
    case START: {
      if (pulseFirst && rstPin >= 0 && !resume) {              // hard reset first: also frees an IMU that no longer
        pulseFirst = false; pulses++; rstNow = RST_HOST;       // answers on I2C at all
        digitalWrite(rstPin, LOW); delayMicroseconds(50); digitalWrite(rstPin, HIGH);
        justPulsed = true; phase = START;
        nextUs = now + BOOT_WAIT_US;
        return false;
      }
      phase = START;
      starts++;
      bus->speed(bus->bootHz);
      // the mux does not answer: the bus is the problem, not this IMU. It is never reset for that, and the time does
      // not count towards holdUs
      if (!bus->mux.verify(ch)) {
        if (down && muxMiss < 0xFFFF) muxMiss++;
        absent = false; fail("nomux", now, resume ? RESUME_RETRY_US : RETRY_US); return true;
      }
      addr = 0;
      for (uint8_t a : ADDRS) {                                // probe with a 4-byte read: the BNO085 logs an empty
        bus->transfers++;                                      // write as "host write too short" and can stop answering
        w->requestFrom(a, (uint8_t)4);
        bool ack = w->available() == 4;
        while (w->available()) w->read();
        if (ack) { addr = a; break; }
      }
      if (!addr) {
        justPulsed = false;
        if (down && imuMiss < 0xFFFF) imuMiss++;
        if (resume && !adopt) {                                // lost while running and it does not answer: an open
          if (!absent) { absent = true; absentSinceUs = now; } // contact looks like this, and the chip runs on behind
          if (now - absentSinceUs < holdUs) { fail("noimu", now, RESUME_RETRY_US); return true; }   // it. Keep looking,
        }                                                      // reset it only after holdUs
        resume = false; adopt = false;
        fail("noimu", now, RETRY_US);
        return true;
      }
      if (resume) {                                            // lost while running: no reset yet. Running still =
        resume = false; resuming = true; absent = false;       // its reports come by themselves (i2c); it answered but
        pending = 0; errRun = 0; duds = 0;                     // was silent = Set Feature again (RESUME_CFG_TRIES)
        bool silent = !adopt && !strcmp(lostWhy, "silent");
        tries = silent ? 1 : 0;
        if (silent) { phase = CONFIG; cfgStep = 0; }
        else { phase = WAIT; phaseUs = now; }
        nextUs = now;
        return true;
      }
      resuming = false;
      rstNow = RST_HOST;
      resets++;
      justPulsed = false;
      {                                                        // always a soft reset too: then start-up works the same
        uint8_t cmd = 1;                                       // whether or not the RST wire is really connected
        if (!writePacket(1, &cmd, 1)) { fail("noimu", now, RETRY_US); return true; }   // (channel 1, command 1 = reset)
      }
      memset(seq, 0, sizeof seq);
      bootPkts = 0; sawReset = false; sawFeature = false; lastChan = 0xFF; lastLen = 0;
      phase = BOOT; phaseUs = now; quietUs = now; resetSeen = false; gotAny = false; pending = 0; errRun = 0;
      nextUs = now + BOOT_WAIT_US;
      return true;
    }

    case CONFIG: {
      bus->speed(bus->bootHz);
      if (!bus->mux.select(ch)) { ioError(now); return true; }
      if (!sendFeature(now)) return true;
      if (cfgStep < NFEATURES) { nextUs = now + 2000; return true; }   // the next Set Feature after a short pause
      phase = WAIT; phaseUs = now; nextUs = now + 2000;
      return true;
    }

    case BOOT:
    case WAIT:
    case RUN: {
      bus->speed(phase == RUN ? bus->runHz : bus->bootHz);
      if (!bus->mux.select(ch)) { ioError(now); return true; }
      if (!pending && phase == RUN && cfgPending) {             // extras switched on / off while running
        if (!sendFeature(now)) return true;
        cfgPending = cfgStep < NFEATURES;
        nextUs = now + 2000;
        return true;
      }
      if (!pending && phase == RUN && pidPending && !cfgPending) {   // ask why it started (2.7; answered on channel 2)
        uint8_t p[2] = {SH2_PID_REQ, 0};
        if (!writePacket(2, p, sizeof p)) { ioError(now); return true; }
        pidPending = false; pidWanted = true;
        nextUs = now + 2000;
        return true;
      }
      if (!pending) {
        if (phase == RUN && intPin >= 0 && digitalRead(intPin) == HIGH) {   // INT high = nothing waiting
          if (now - lastRepUs > lostUs) lost("silent", now); else nextUs = now + 200;
          return false;
        }
        polls++;
        int n = readHeader();
        if (n < 0) { ioError(now); return true; }
        errRun = 0;
        if (n == 0) { noData(now); return true; }
        lastHdrLen = n;
        pending = n; nextUs = now + gapUs;
        return true;
      }
      int n = readPacket();
      if (n < 0) { ioError(now); return true; }
      if (n == 0) {                                            // "not ready": ask again after a pause, a few times
        if (++duds > 5) { pending = 0; duds = 0; }
        nextUs = now + gapUs;
        return true;
      }
      pending = 0; duds = 0; errRun = 0;
      gotAny = true; quietUs = now;
      bool rep = parse(now);
      if (phase == RUN && rep) nextUs = lastRepUs + reportUs * 6 / 10;   // next report due in reportUs: look at 60 %
      else nextUs = now + (phase == BOOT ? 500 : 300);                   // more may be queued
      return true;
    }
  }
  return false;
}
