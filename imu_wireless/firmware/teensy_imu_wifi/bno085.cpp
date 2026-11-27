#include "bno085.h"

uint32_t Bno085::reportUs = 9000;
uint32_t Bno085::gapUs = 200;
uint32_t Bno085::lostUs = 300000;
void (*Bno085::onState)(Bno085&) = nullptr;

static const uint8_t ADDRS[2] = {0x4A, 0x4B};     // Adafruit BNO085 default first, then the DI-bridged / SparkFun address
static const uint8_t SH2_GRV = 0x08;              // game rotation vector (accelerometer + gyroscope, no magnetometer)
static const uint16_t READ_MAX = 128;             // per I2C read (Teensy Wire buffer is 136)
static const uint32_t BOOT_WAIT_US = 150000;      // after a reset the BNO085 does not answer for ~100 ms
static const uint32_t BOOT_TIMEOUT_US = 1500000;
static const uint32_t WAIT_TIMEOUT_US = 300000;   // first report after Set Feature
static const uint32_t RETRY_US = 1000000;         // a failed start is tried again after this

void Bno085::begin(uint32_t now, uint32_t firstDelayUs) {
  if (intPin >= 0) pinMode(intPin, INPUT_PULLUP);
  if (rstPin >= 0) { pinMode(rstPin, OUTPUT); digitalWrite(rstPin, HIGH); }
  phase = RETRY; nextUs = now + firstDelayUs;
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
  bus->mux.invalidate();
  setReason(why, wasRunning);
}

void Bno085::ioError(uint32_t now) {
  errors++; bus->errors++; errRun++;
  pending = 0;
  bus->mux.invalidate();                        // the next transaction selects and verifies the channel again
  nextUs = now + 1000;
  uint8_t limit = phase == BOOT ? 30 : 10;      // while booting the IMU may not answer for a while
  if (errRun >= limit) {
    errRun = 0;
    fail(phase == RUN ? "lost" : phase == BOOT || phase == WAIT || phase == CONFIG ? "nostart" : "noimu", now,
         phase == RUN ? 50000 : RETRY_US);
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
    if (phase == RUN) {                                        // it reset by itself (brown-out, ESD): set it up again
      phase = BOOT; phaseUs = now; gotAny = true; quietUs = now;
      setReason("lost", true);
    } else if (phase == WAIT) {                                // a late start-up message: let it finish, then configure
      phase = BOOT; phaseUs = now; gotAny = true; quietUs = now;
    }
    return false;
  }
  if (chan != 3) return false;                                 // command responses: nothing needed
  bool got = false;
  for (int i = 4; i < pktLen;) {
    uint8_t id = pkt[i];
    if (id == 0xFB || id == 0xFA) { i += 5; continue; }        // base timestamp / timestamp rebase
    if (id == SH2_GRV && i + 12 <= pktLen) {
      int16_t qi = (int16_t)(pkt[i + 4] | pkt[i + 5] << 8), qj = (int16_t)(pkt[i + 6] | pkt[i + 7] << 8);
      int16_t qk = (int16_t)(pkt[i + 8] | pkt[i + 9] << 8), qr = (int16_t)(pkt[i + 10] | pkt[i + 11] << 8);
      const float s = 1.0f / 16384.0f;                         // Q14
      q[0] = qr * s; q[1] = qi * s; q[2] = qj * s; q[3] = qk * s;
      accuracy = pkt[i + 2] & 3;
      reports++; reportsWin++;                                 // every report (a packet can hold several)
      got = true; i += 12; continue;
    }
    break;                                                     // only GRV is enabled; anything else ends the walk
  }
  if (got) {
    lastRepUs = now; fresh = true;
    if (phase != RUN) { phase = RUN; errRun = 0; setReason("ok", true); }   // reports flow: it runs, whatever stage it was in
  }
  return got;
}

// a poll found nothing waiting
void Bno085::noData(uint32_t now) {
  emptyPolls++;
  switch (phase) {
    case BOOT:
      if ((resetSeen && now - quietUs > 20000) || (gotAny && now - quietUs > 80000)) {
        phase = CONFIG; tries = 0; nextUs = now;               // start-up messages done
      } else if (now - phaseUs > BOOT_TIMEOUT_US) {
        fail("nostart", now, RETRY_US);              // answered the reset, never finished starting
      } else nextUs = now + 5000;
      break;
    case WAIT:
      if (now - phaseUs > WAIT_TIMEOUT_US) {
        if (++tries < 3) { phase = CONFIG; nextUs = now; }
        else fail("nostart", now, RETRY_US);
      } else nextUs = now + 1000;
      break;
    case RUN:
      if (now - lastRepUs > lostUs) fail("lost", now, 50000);
      else nextUs = now + 600;                                 // the report is due any moment
      break;
    default: nextUs = now + 1000;
  }
}

bool Bno085::step(uint32_t now) {
  if ((int32_t)(now - nextUs) < 0) return false;
  TwoWire* w = bus->w;
  switch (phase) {
    case RETRY:
    case START: {
      phase = START;
      starts++;
      bus->speed(bus->bootHz);
      if (!bus->mux.verify(ch)) { fail("nomux", now, RETRY_US); return true; }
      addr = 0;
      for (uint8_t a : ADDRS) {                                // probe with a 4-byte read: the BNO085 logs an empty
        bus->transfers++;                                      // write as "host write too short" and can stop answering
        w->requestFrom(a, (uint8_t)4);
        bool ack = w->available() == 4;
        while (w->available()) w->read();
        if (ack) { addr = a; break; }
      }
      if (!addr) { fail("noimu", now, RETRY_US); return true; }
      resets++;
      if (rstPin >= 0) {                                       // hard reset: RST low >= 10 ns
        digitalWrite(rstPin, LOW); delayMicroseconds(20); digitalWrite(rstPin, HIGH);
      } else {
        uint8_t cmd = 1;                                       // channel 1 (executable), command 1 = reset
        if (!writePacket(1, &cmd, 1)) { fail("noimu", now, RETRY_US); return true; }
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
      uint32_t iv = reportUs;
      uint8_t p[17] = {0xFD, SH2_GRV, 0, 0, 0,                 // Set Feature: report id, flags, change sensitivity
                       (uint8_t)iv, (uint8_t)(iv >> 8), (uint8_t)(iv >> 16), (uint8_t)(iv >> 24),   // report interval, us
                       0, 0, 0, 0,                             // batch interval
                       0, 0, 0, 0};                            // sensor-specific
      if (!writePacket(2, p, sizeof p)) { ioError(now); return true; }
      phase = WAIT; phaseUs = now; nextUs = now + 2000;
      return true;
    }

    case BOOT:
    case WAIT:
    case RUN: {
      bus->speed(phase == RUN ? bus->runHz : bus->bootHz);
      if (!bus->mux.select(ch)) { ioError(now); return true; }
      if (!pending) {
        if (phase == RUN && intPin >= 0 && digitalRead(intPin) == HIGH) {   // INT high = nothing waiting
          if (now - lastRepUs > lostUs) fail("lost", now, 50000); else nextUs = now + 200;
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
