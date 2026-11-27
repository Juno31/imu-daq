// =====================================================================
//  SID Lab spine brace - Teensy 4.1 IMU logger: 6 x BNO086/BNO085 (game rotation vector) through 2 muxes,
//  framed by the NI DAQ clock, recorded to the built-in SD card and streamed over USB.
//
//  WIRING
//   Bus A = Wire1: pin 16 SCL1 (yellow), pin 17 SDA1 (blue) -> Mux A (0x70): ch0 T1, ch1 T7, ch2 T12 (ch3 free)
//   Bus B = Wire : pin 19 SCL  (yellow), pin 18 SDA  (blue) -> Mux B (0x70): ch0 L3, ch1 L5, ch2 S2 (ch3 free)
//   Red = 3.3 V, black = GND. BNO086 / SparkFun at 0x4B; Adafruit BNO085 (default 0x4A) also found, per pod (see startPods).
//   pin 4 <- DAQ frame clock (6363 counter output, 3.3 V logic; divider if 5 V).  Teensy pins are NOT 5 V tolerant.
//   pin 2 -> SYNC: one pulse per frame, recorded on DAQ terminal 59. Its width carries the frame number (see syncWidth),
//            so the SD backup can be put on the DAQ time axis even if the data line fails.
//   pin 1 (TX1) -> DAQ P0.0 digital input: the frame data as a binary packet (see sendPacket, tools/record_daq.py).
//   DAQ GND = Teensy GND.
//
//  HOW IT WORKS
//   - One frame per rising edge on pin 4 (FRAME_CLOCK 1). Frame k = edge k; a skipped edge skips a frame number.
//   - Each pod is read when its next report is due; bus A and bus B are read at the same time.
//   - Each DAQ recording becomes one file on the SD card (TRIAL001.CSV, ...): the first edge opens it (frame 0),
//     0.5 s without edges closes it. The file is saved every second; after a power cut it is repaired at power-up.
//   - Failures: a pod or bus that stops answering is retried slowly (the others keep running); a hang resets the
//     Teensy after 2 s (watchdog). Pods are started without a reset, so restarts are safe while they stream.
//
//  OUTPUT (USB and SD, same format), one line per frame:
//    F,frame,t_us, then per pod: ok,fresh,w,x,y,z, then per pod: age_us
//    t_us = edge time (Teensy clock); age_us = how old that pod's quaternion was at the edge.
//  Lines starting with '#' are status (every 2 s: rate per pod, I2C errors, bus load, DAQ edges).
//
//  SERIAL COMMANDS: s status | q quiet (status only) | v frame lines on | h column header | r restart pods
//                   D send the last closed SD file | R send the file repaired at power-up
//
//  BOARD: Teensy 4.1, USB Type "Serial". No extra library (SdFat comes with Teensyduino).
//  See README.md for the full guide.
// =====================================================================
#include <Wire.h>

// ---------------- settings ----------------
#ifndef I2C_CLOCK
#define I2C_CLOCK 400000
#endif
// ---- the two settings to check before uploading ----
#ifndef FRAME_CLOCK
#define FRAME_CLOCK 2                // 2 = Teensy's own 120 Hz frame clock (normal use): every frame is timestamped on the DAQ by
#endif                               //     its data packet (pin 1 -> P0.0), so no clock wire from the DAQ is needed
                                     // 1 = DAQ clock: one frame per rising edge on pin 4 (needs a 5 V -> 3.3 V divider)
                                     // 0 = Teensy's own clock, no SD card
#ifndef TEST_COMMANDS
#define TEST_COMMANDS 0              // 1 = also accept 'H' (hang) and 'K' (reset) for testing the watchdog / power-cut repair
#endif
#ifndef FRAME_PERIOD_US
#define FRAME_PERIOD_US 8333         // = the DAQ clock period: 8333 = 120 Hz (tested), 10000 = 100 Hz. Sets the pod report
#endif                               //   rate (1 ms faster than the frames) and, with FRAME_CLOCK 2 / 0, the frame rate.
const int      FRAME_IN_PIN = 4;     // DAQ counter output (PFI) -> divider -> pin 4. Teensy pins are NOT 5 V tolerant.
#ifndef SD_LOG
#define SD_LOG 1                     // with a DAQ clock: one CSV per DAQ recording on the built-in SD card (TRIAL001.CSV, ...)
#endif
#if SD_LOG && FRAME_CLOCK && defined(__IMXRT1062__)
#define USE_SD 1
#include "SdFat.h"
#include "RingBuf.h"
#else
#define USE_SD 0
#endif
const uint32_t I2C_HZ    = I2C_CLOCK; // streaming; BNO086 max 400 kHz. Pods are started at 100 kHz (see startPods)
const uint32_t FRAME_US  = FRAME_PERIOD_US;
const uint16_t REPORT_MS = FRAME_US / 1000 - 1;    // 8333 us -> 7 ms, 10000 us -> 9 ms: pods report a little faster than
                                                  // the frames, so every frame gets a new quaternion despite clock drift
const uint32_t SYNC_US   = 1000;      // normal SYNC pulse; the frame code adds 2.5 ms "1" bits and a 4 ms block marker
// Frame code: frame % 64 == 0 -> 4 ms marker; the next 32 frames carry bit k-1 of the block number (frame / 64):
// 2.5 ms = 1, 1 ms = 0; all other frames 1 ms. Frame = block * 64 + position (tools/record_daq.py sync_frames).
uint32_t syncWidthUs = SYNC_US;
const int      SYNC_PIN  = 2;
const int      LED_PIN   = 13;
const uint8_t  MUX_ADDR  = 0x70;
const uint8_t  BNO_ADDR  = 0x4B;     // tried first (SparkFun BNO086, senior's brace)
const uint8_t  BNO_ADDR_ALT = 0x4A;  // then this (Adafruit BNO085 default, DI pin not tied to 3V)
const uint8_t  GRV_PACKET = 33;      // 4 header + 5 timestamp + 2 x 12 game-rotation-vector bytes: two queued reports
                                     // arrive in one transfer (bytes past the packet end read as zeros on the hardware)
#ifndef CONT_GAP_US
#define CONT_GAP_US 200              // pause before reading the next piece of a long packet (see readPod)
#endif
const int      PKT_BUF   = 256;      // packet buffer (longest packet kept for parsing)

struct Bus { TwoWire* w; const char* name; int8_t chan; uint32_t errors; uint32_t reads; uint32_t busyUs; uint8_t rr;
             uint16_t errRun; uint32_t holdUntilUs; uint32_t xferUs, xferN; };   // xfer: first-read time per pod (status line)   // errRun: errors in a row on this bus; held = skipped until holdUntilUs
struct Rx { IMXRT_LPI2C_t* port; uint8_t buf[PKT_BUF]; int want, got; bool done, err; };   // one non-blocking read (see readPair)
Bus busA = {&Wire1, "A", -1, 0, 0, 0};
Bus busB = {&Wire, "B", -1, 0, 0, 0};

struct Pod {
  const char* name; Bus* bus; uint8_t chan;
  bool ok; bool fresh; float q[4];
  uint32_t lastRepUs, nextPollUs, updates, updatesWin, emptyReads, framesFresh;
  uint16_t errRun;                     // errors in a row: from 10 on, this pod is only retried every POD_RETRY_US
  uint8_t seq2;                        // SHTP sequence number of our writes on channel 2 (control)
  uint8_t addr;                        // I2C address this pod answered at (BNO_ADDR or BNO_ADDR_ALT, set in startPods)
};
Pod pods[] = {
  {"T1", &busA, 0}, {"T7", &busA, 1}, {"T12", &busA, 2},      // second set: six IMUs (senior's brace: 8, C7 ... S1)
  {"L3", &busB, 0}, {"L5", &busB, 1}, {"S2", &busB, 2},
};
const int NPODS = sizeof(pods) / sizeof(pods[0]);
static_assert(NPODS <= 8, "ok/fresh bits in the DAQ packet are one byte");

uint32_t frame = 0, nextFrameUs = 0, lastFrameUs = 0, syncHighUs = 0, lastFallUs = 0, lateResyncs = 0;
uint32_t statUs = 0, maxLoopUs = 0, loopStartUs = 0;
bool syncHigh = false, verbose = true;
volatile uint32_t edgeCount = 0, edgeUs = 0;    // external / simulated frame clock edges
const uint32_t EDGE_Q = 16;                     // edge times kept: the loop can stall ~130 ms (SD save) without losing a frame
volatile uint32_t edgeT[EDGE_Q];
uint32_t edgesDone = 0, missedEdges = 0, maxEdgeLagUs = 0;
uint32_t settleUntilMs = 0;                     // no SD trial starts until the pods have settled after start-up
void onFrameEdge() {                            // pin 4 rising edge (or the simulated clock)
  uint32_t t = micros();
  if (edgeCount && t - edgeUs < 1000) return;   // ringing on the cable (us-scale): one frame per real edge
  edgeT[edgeCount % EDGE_Q] = t;
  edgeUs = t; edgeCount++;
}
#if FRAME_CLOCK == 2
IntervalTimer simClock;
#endif

// ---------------- IMU data to the DAQ ----------------
// One binary packet per frame on Serial1 TX (pin 1) -> DAQ digital input P0.0 (terminal 65), so the DAQ records the
// IMU data with the EMG on one clock (tools/record_daq.py decodes it). 12 + 12 x NPODS + 2 bytes (6 pods: 86), little-endian:
//   A5 5A | frame u32 | t_us u32 | ok bits u8 | fresh bits u8 | NPODS x (w,x,y,z) int16 Q14 | NPODS x age_us int32 | Fletcher-16
// The first start bit goes out at the frame (with the SYNC pulse), unless an earlier packet is still sending.
const uint32_t DATA_BAUD = 230400;   // 86 bytes = 3.7 ms per frame (8 pods: 110 bytes, 4.8 ms): fits 120 Hz (8.3 ms)
static uint8_t dataTxMem[2048];      // ~18 packets: catch-up frames after a stall never block the loop
uint32_t dataDropped = 0;

void sendPacket(uint32_t fr, uint32_t t, uint8_t freshBits) {
  uint8_t b[12 + NPODS * 12 + 2]; int n = 0; uint8_t okBits = 0;
  b[n++] = 0xA5; b[n++] = 0x5A;
  memcpy(b + n, &fr, 4); n += 4; memcpy(b + n, &t, 4); n += 4;
  for (int i = 0; i < NPODS; i++) if (pods[i].ok) okBits |= 1 << i;
  b[n++] = okBits; b[n++] = freshBits;
  for (int i = 0; i < NPODS; i++) for (int k = 0; k < 4; k++) { int16_t v = lroundf(pods[i].q[k] * 16384.0f); memcpy(b + n, &v, 2); n += 2; }
  for (int i = 0; i < NPODS; i++) { int32_t a = pods[i].ok ? (int32_t)(t - pods[i].lastRepUs) : 0; memcpy(b + n, &a, 4); n += 4; }
  uint8_t s1 = 0, s2 = 0; for (int i = 2; i < n; i++) { s1 += b[i]; s2 += s1; }
  b[n++] = s1; b[n++] = s2;
  if (Serial1.availableForWrite() < n) { dataDropped++; return; }   // never block: the frame is still on SD / USB
  Serial1.write(b, n);
}

// ---------------- mux ----------------
bool selectChan(Bus& b, uint8_t ch) {
  if (b.chan == (int8_t)ch) return true;
  b.w->beginTransmission(MUX_ADDR);
  b.w->write((uint8_t)(1 << ch));
  if (b.w->endTransmission() != 0) { b.errors++; b.chan = -1; return false; }
  b.chan = ch;
  return true;
}

// ---------------- one report in one transfer ----------------
int finishPod(Pod& p, uint8_t* buf, int n, uint32_t t0);
uint16_t lastPktLen = 0;              // length field of the last packet read (0 = nothing queued)
// returns 1 = new quaternion, 0 = nothing waiting, -1 = I2C error
int readPod(Pod& p) {
  Bus& b = *p.bus;
  if (!selectChan(b, p.chan)) return -1;
  uint32_t t0 = micros();
  uint8_t buf[PKT_BUF];
  b.w->requestFrom(p.addr, GRV_PACKET);
  int n = b.w->available();   // not requestFrom's return: on a Teensy 4 it returns 4 when the bus is busy (timeout), with no data
  b.reads++;
  if (n < 4) { while (b.w->available()) b.w->read(); b.errors++; b.busyUs += micros() - t0; return -1; }
  for (int i = 0; i < n; i++) buf[i] = b.w->read();
  return finishPod(p, buf, n, t0);
}

// The first n bytes of a packet are in buf (PKT_BUF long): read the rest of a long packet, then parse.
int finishPod(Pod& p, uint8_t* buf, int n, uint32_t t0) {
  Bus& b = *p.bus;
  uint16_t len = (uint16_t)(buf[0] | (buf[1] << 8)) & 0x7FFF;
  bool fragment = buf[1] & 0x80;                      // continuation of a packet we lost track of: drain it, don't parse it
  uint8_t channel = buf[2];
  lastPktLen = len;
  if (len == 0) { b.busyUs += micros() - t0; return 0; }
  if (len > 512) { b.errors++; b.busyUs += micros() - t0; return -1; }  // garbage header (e.g. 0xFF bytes): don't chase 32 KB of continuations
  int have = n < (int)len ? n : (int)len;              // bytes of this packet received, header included
  // A longer packet (several reports queued) comes in pieces. Each piece starts with a new 4-byte header
  // (length = what is still to come + 4). A real BNO086 answers a read that follows another back to back
  // with all zeros ("not ready", seen on the hardware): wait CONT_GAP_US first, and if zeros still come, ask again.
  int duds = 0;
  while (have < (int)len) {
    delayMicroseconds(CONT_GAP_US);                   // BNO086 answers zeros to a read that comes right after another
    int want = (int)len - have + 4; if (want > 128) want = 128;   // Teensy Wire buffer is 136 bytes
    b.w->requestFrom(p.addr, (uint8_t)want);
    int m = b.w->available();
    b.reads++;
    if (m < 4) { b.errors++; break; }
    uint8_t h0 = b.w->read(), h1 = b.w->read(); b.w->read(); b.w->read();
    if (((h0 | (h1 << 8)) & 0x7FFF) == 0) {            // "not ready" reply
      while (b.w->available()) b.w->read();
      if (++duds > 5) { b.errors++; break; }
      continue;
    }
    for (int i = 0; i < m - 4; i++) { uint8_t v = b.w->read(); if (have < (int)len) { if (have < PKT_BUF) buf[have] = v; have++; } }
  }
  b.busyUs += micros() - t0;
  if (fragment || channel != 3) return 0;             // fragments, control / command messages: ignore
  int end = have < PKT_BUF ? have : PKT_BUF;
  bool got = false;
  for (int i = 4; i < end;) {                         // walk the reports in this packet, keep the newest quaternion
    uint8_t id = buf[i];
    if (id == 0xFB || id == 0xFA) { i += 5; continue; }  // timestamp / rebase
    if (id == 0x08 && i + 12 <= end) {                 // game rotation vector, Q14
      int16_t qi = (int16_t)(buf[i + 4] | buf[i + 5] << 8), qj = (int16_t)(buf[i + 6] | buf[i + 7] << 8);
      int16_t qk = (int16_t)(buf[i + 8] | buf[i + 9] << 8), qr = (int16_t)(buf[i + 10] | buf[i + 11] << 8);
      const float s = 1.0f / 16384.0f;
      p.q[0] = qr * s; p.q[1] = qi * s; p.q[2] = qj * s; p.q[3] = qk * s;
      got = true; i += 12; continue;
    }
    break;                                            // any other report: stop (only GRV is enabled)
  }
  return got ? 1 : 0;
}

// Bookkeeping after a read: r = 1 new quaternion, 0 nothing waiting, -1 I2C error
// Breakage (cable cut, dead pod, bus held low): stop hammering it, so the other pods and the frames keep going.
const uint16_t ERR_LIMIT = 10;
const uint32_t POD_RETRY_US = 200000, BUS_HOLD_US = 1000000;
void afterRead(Pod& p, int r) {
  uint32_t now = micros();
  Bus& b = *p.bus;
  if (r < 0) {
    if (++b.errRun == ERR_LIMIT) { b.holdUntilUs = now + BUS_HOLD_US; Serial.printf("# bus %s: %u errors in a row, pausing it 1 s\n", b.name, ERR_LIMIT); }
    if (++p.errRun >= ERR_LIMIT) {
      if (p.errRun == ERR_LIMIT) Serial.printf("# %s: no answer (%u errors in a row), retrying every 0.2 s\n", p.name, ERR_LIMIT);
      p.nextPollUs = now + POD_RETRY_US;
      return;
    }
  } else {
    if (p.errRun >= ERR_LIMIT) Serial.printf("# %s: answering again\n", p.name);
    p.errRun = 0; b.errRun = 0;
  }
  if (r == 1) {
    p.fresh = true; p.updates++; p.updatesWin++; p.lastRepUs = now;
    p.nextPollUs = now + (uint32_t)REPORT_MS * 700;   // next report due in REPORT_MS; look again at 70 %
  } else {
    if (r == 0) p.emptyReads++;
    p.nextPollUs = now + 300;                // nothing yet (or an error): try again in 0.3 ms
  }
}

// Next pod on bus b whose report is due, round robin so every pod gets its turn.
Pod* nextDue(Bus& b) {
  uint32_t now = micros();
  if (b.errRun >= ERR_LIMIT && (int32_t)(now - b.holdUntilUs) < 0) return nullptr;   // bus paused after errors
  for (int k = 1; k <= NPODS; k++) {
    int i = (b.rr + k) % NPODS; Pod& p = pods[i];
    if (p.bus != &b || !p.ok || (int32_t)(now - p.nextPollUs) < 0) continue;
    b.rr = i; return &p;
  }
  return nullptr;
}

// Non-blocking read on one bus, straight on the Teensy 4 LPI2C registers (Wire would block until done).
// When the 4-byte receive FIFO is full the controller holds SCL, so no byte is lost while we serve the other bus.
IMXRT_LPI2C_t* portOf(Bus& b) { return b.w == &Wire ? &IMXRT_LPI2C1 : b.w == &Wire1 ? &IMXRT_LPI2C3 : &IMXRT_LPI2C4; }

void rxStart(Rx& r, Bus& b, uint8_t addr, int n) {
  r.port = portOf(b); r.want = n; r.got = 0; r.done = r.err = false;
  r.port->MSR = 0x00007F00;                          // clear flags left by the last transfer
  r.port->MTDR = LPI2C_MTDR_CMD_START | (addr << 1) | 1;
  r.port->MTDR = LPI2C_MTDR_CMD_RECEIVE | (n - 1);
  r.port->MTDR = LPI2C_MTDR_CMD_STOP;
}

void rxPoll(Rx& r, uint32_t t0) {
  IMXRT_LPI2C_t* pt = r.port;
  while ((pt->MFSR >> 16) & 7) { uint32_t d = pt->MRDR; if (!(d & LPI2C_MRDR_RXEMPTY) && r.got < PKT_BUF) r.buf[r.got++] = d; }
  uint32_t st = pt->MSR;
  if ((st & (LPI2C_MSR_NDF | LPI2C_MSR_ALF | LPI2C_MSR_FEF | LPI2C_MSR_PLTF)) || micros() - t0 > 5000) {
    pt->MCR |= LPI2C_MCR_RTF | LPI2C_MCR_RRF;       // same recovery as Wire: flush, try to send a stop
    pt->MTDR = LPI2C_MTDR_CMD_STOP;
    r.err = r.done = true; return;
  }
  if (r.got >= r.want && (st & LPI2C_MSR_SDF)) r.done = true;
}

// Read one due pod on each bus at the same time (either may be null), then parse each.
bool rxInFlight = false;                       // sdService waits while set: a card save (up to ~40 ms) would time out the reads
void readPair(Pod* a, Pod* b) {
  static Rx rx[2];
  Pod* pp[2] = {a, b}; bool act[2] = {false, false};
  uint32_t t0 = micros();
  for (int k = 0; k < 2; k++) {
    if (!pp[k]) continue;
    if (selectChan(*pp[k]->bus, pp[k]->chan)) { rxStart(rx[k], *pp[k]->bus, pp[k]->addr, GRV_PACKET); pp[k]->bus->reads++; act[k] = true; }
    else afterRead(*pp[k], -1);
  }
  rxInFlight = true;
  while ((act[0] && !rx[0].done) || (act[1] && !rx[1].done)) {
    for (int k = 0; k < 2; k++) if (act[k] && !rx[k].done) {
      rxPoll(rx[k], t0);
      if (rx[k].done && !rx[k].err) { pp[k]->bus->xferUs += micros() - t0; pp[k]->bus->xferN++; }   // read time per bus
    }
    serviceFrame();                                  // keep the frame clock and SYNC pulse on time while waiting
  }
  rxInFlight = false;
  for (int k = 0; k < 2; k++) {
    if (!act[k]) continue;
    Bus& bus = *pp[k]->bus; int r;
    if (rx[k].err || rx[k].got < 4) { bus.errors++; bus.busyUs += micros() - t0; r = -1; }
    else r = finishPod(*pp[k], rx[k].buf, rx[k].got, t0);   // long packets: rest read with Wire (rare)
    afterRead(*pp[k], r);
  }
}

// ---------------- watchdog ----------------
// If the loop ever stops (a hang anywhere), the Teensy resets itself after ~2 s (WDT_TICKS). That is safe now: the pods
// restart without a reset (startPod), and an open SD file is repaired at power-up.
const uint16_t WDT_TICKS = 65000;            // ~2 s at the 32.768 kHz low-power clock
uint32_t resetCause = 0;                     // SRC_SRSR at power-up; bit 7 = watchdog (WDOG3)
void watchdogStart() {
  CCM_CCGR5 |= CCM_CCGR5_WDOG3(3);
  noInterrupts();
  WDOG3_CNT = 0xD928C520;                    // unlock
  while (!(WDOG3_CS & (1 << 11))) {}         // ULK
  WDOG3_WIN = 0;
  WDOG3_TOVAL = WDT_TICKS;
  WDOG3_CS = (1 << 13) | (1 << 8) | (1 << 7) | (1 << 5);   // 32-bit refresh | LPO clock | enable | allow updates
  while (!(WDOG3_CS & (1 << 10))) {}         // RCS: new settings active
  interrupts();
}
inline void wdtFeed() { WDOG3_CNT = 0xB480A602; }

// ---------------- start-up ----------------
// Start one pod without a soft reset, so it works the same on a pod that was just powered on and on one that is
// still streaming from before (Teensy reset, 'r', watchdog). (The SparkFun library's begin() resets the pod and
// then reads it in a way that often left the bus locked; it is no longer used.)
//  1. read away whatever is queued (start-up messages, or old reports), with the same reader as the main loop
//  2. send one Set Feature command: game rotation vector every REPORT_MS
//  3. wait for the first quaternion
// Adafruit BNO085 (0x4A) often ignores the Set Feature when it is still streaming from before, or right after power-up:
// if no quaternion comes, startPod soft-resets the pod (SHTP channel 1, command 1), reads away its boot messages and
// tries once more with a longer wait. A pod that starts on the first try (the senior's BNO086) is never reset.
bool startPodOnce(Pod& p, uint32_t waitMs);
bool startPod(Pod& p) {
  if (startPodOnce(p, 400)) return true;
  static uint8_t seq1 = 0;
  Bus& b = *p.bus;
  uint8_t rst[5] = {5, 0, 1, seq1++, 1};                        // SHTP header: length 5, channel 1 (executable); 1 = reset
  b.w->beginTransmission(p.addr); b.w->write(rst, sizeof rst);
  if (b.w->endTransmission() != 0) return false;
  uint32_t t0 = millis();
  while (millis() - t0 < 300) { wdtFeed(); delay(10); }          // reboot
  for (int k = 0; k < 2; k++) if (startPodOnce(p, 800)) return true;
  return false;
}

bool startPodOnce(Pod& p, uint32_t waitMs) {
  Bus& b = *p.bus;
  uint32_t t0 = millis(); int empty = 0;
  while (millis() - t0 < 400 && empty < 3) { wdtFeed(); readPod(p); empty = lastPktLen == 0 ? empty + 1 : 0; delay(2); }
  uint32_t iv = (uint32_t)REPORT_MS * 1000;
  uint8_t cmd[21] = {21, 0, 2, 0,                               // SHTP header: length 21, channel 2 (control), seq
                     0xFD, 0x08, 0, 0, 0,                       // Set Feature: game rotation vector, flags, sensitivity
                     (uint8_t)iv, (uint8_t)(iv >> 8), (uint8_t)(iv >> 16), (uint8_t)(iv >> 24),   // report interval, us
                     0, 0, 0, 0, 0, 0, 0, 0};                   // batch interval, sensor-specific
  bool sent = false;
  for (int k = 0; k < 3 && !sent; k++) {
    cmd[3] = p.seq2++;
    b.w->beginTransmission(p.addr); b.w->write(cmd, sizeof cmd);
    sent = b.w->endTransmission() == 0;
    if (!sent) delay(10);
  }
  if (!sent) return false;
  t0 = millis();
  while (millis() - t0 < waitMs) { wdtFeed(); if (readPod(p) == 1) return true; delay(2); }
  return false;
}


// <pod>_age_us = frame time minus the time that pod's newest quaternion was read (0-1 report interval; can be
// slightly negative: read after the edge). The sample was measured at about t_us - age_us.
int headerLine(char* b, int n) {
  int L = snprintf(b, n, "F,frame,t_us");
  for (int i = 0; i < NPODS; i++) L += snprintf(b + L, n - L, ",%s_ok,%s_fresh,%s_w,%s_x,%s_y,%s_z",
      pods[i].name, pods[i].name, pods[i].name, pods[i].name, pods[i].name, pods[i].name);
  for (int i = 0; i < NPODS; i++) L += snprintf(b + L, n - L, ",%s_age_us", pods[i].name);
  return L;
}

void printHeader() {
  char b[800]; headerLine(b, sizeof b);
  Serial.print("# columns: "); Serial.println(b);
}

#if USE_SD
// ---------------- SD card: one file per DAQ recording ----------------
// The next file is created and pre-allocated while idle ("armed"), so the first DAQ edge only flips a flag.
// Frames go into a RAM ring buffer; one 512-byte sector is written whenever the card is not busy, so the card's
// occasional 10-100 ms erase pauses never block the frame loop. No edge for TRIAL_GAP_US = end of the recording.
const uint64_t SD_FILE_BYTES = 256ULL << 20;    // pre-allocated per file: ~70 min at 125 frames/s
const uint32_t TRIAL_GAP_US  = 500000;
SdFs sd; FsFile sdFile;
RingBuf<FsFile, 256 * 512> rb;                  // 128 KB = ~2 s of frames
bool sdOk = false, armed = false, trialOpen = false;
char trialName[16] = "", lastTrial[16] = "";
uint32_t trialFrames = 0, sdOverruns = 0, sdMaxUsed = 0;
const uint32_t SD_SAVE_US = 1000000;           // save the file every second: a power cut loses at most ~1 s
uint32_t lastSaveUs = 0, maxSaveUs = 0;
char bootReport[160] = "", repairedName[32] = "";

// ---- repair after a power cut (runs at power-up, before the pods start) ----
// FAT32: a pre-allocated file shows its full size (data, then old card contents): keep only the good frame lines.
// exFAT: the size is what was last saved; cut a half-written last line. Files that never got data are deleted.
static char scanBuf[32768];
uint64_t lastGoodByte(FsFile& f, uint64_t size) {
  f.rewind();
  uint64_t pos = 0, good = 0; int commas = -1; long lastF = -1; uint32_t lastT = 0;
  char line[800]; int L = 0; bool started = false;
  while (pos < size) {
    int n = f.read(scanBuf, sizeof scanBuf);
    wdtFeed();
    if (n <= 0) break;
    for (int i = 0; i < n; i++, pos++) {
      char c = scanBuf[i];
      if (c != '\n') { if (L >= (int)sizeof line - 1) return good; line[L++] = c; continue; }
      line[L] = 0;
      int k = 0; for (int j = 0; j < L; j++) if (line[j] == ',') k++;
      if (!started) {                                   // first line must be our header
        if (strncmp(line, "F,frame,t_us", 12) != 0) return 0;
        commas = k; started = true;
      } else {                                          // frame line: right width, frame and time moving forward
        if (line[0] != 'F' || line[1] != ',' || k != commas) return good;
        char* e; long fr = strtol(line + 2, &e, 10); uint32_t t = strtoul(e + 1, nullptr, 10);
        if (lastF >= 0 && (fr <= lastF || fr > lastF + 2000 || (uint32_t)(t - lastT) > 30000000)) return good;   // old card data, not ours
        lastF = fr; lastT = t;
      }
      good = pos + 1; L = 0;
    }
  }
  return good;
}

void repairFiles() {
  FsFile dir, f; int fixed = 0, removed = 0; char nm[32], first[32] = "";
  if (!dir.open("/")) return;
  while (f.openNext(&dir, O_RDWR)) {
    f.getName(nm, sizeof nm);
    if (strncmp(nm, "TRIAL", 5) != 0 || f.isDir()) { f.close(); continue; }
    uint64_t size = f.fileSize(), keep = lastGoodByte(f, size);
    if (keep == 0) { f.remove(); removed++; continue; }               // reserved but never recorded
    if (keep != size) { f.truncate(keep); fixed++; if (!first[0]) strcpy(first, nm); strcpy(repairedName, nm); }
    else f.truncate(size);                                            // frees unused reserved space (exFAT)
    f.close();
  }
  dir.close();
  snprintf(bootReport, sizeof bootReport, "repaired %d file(s)%s%s, removed %d empty", fixed, fixed ? " e.g. " : "", first, removed);
}

void armTrial() {
  armed = false;
  if (!sdOk) return;
  for (int n = 1; n < 1000; n++) { snprintf(trialName, sizeof trialName, "TRIAL%03d.CSV", n); if (!sd.exists(trialName)) break; }
  if (!sdFile.open(trialName, O_RDWR | O_CREAT | O_TRUNC) || !sdFile.preAllocate(SD_FILE_BYTES)) {
    Serial.printf("# SD: cannot create %s\n", trialName); sdFile.close(); return;
  }
  // The reserved space still holds whatever the card had there before (e.g. deleted recordings). Blank the first
  // sector, so a file that never records has no header and is deleted by repairFiles() after a power cut.
  static uint8_t zeros[512];
  if (sdFile.write(zeros, sizeof zeros) != sizeof zeros || !sdFile.sync() || !sdFile.seekSet(0)) {
    Serial.printf("# SD: cannot prepare %s\n", trialName); sdFile.close(); return;
  }
  rb.begin(&sdFile);
  armed = true;
}

void sdWrite(const char* s, size_t n) {
  if (rb.bytesFree() < n) { sdOverruns++; return; }   // never block: count it (the frame is still on USB)
  rb.write(s, n);
}

void startTrial() {
  lastSaveUs = micros();
  trialOpen = true; trialFrames = 0; sdOverruns = 0; sdMaxUsed = 0;
  char b[800]; int L = headerLine(b, sizeof b); b[L++] = '\n'; sdWrite(b, L);
  Serial.printf("# SD: recording %s\n", trialName);
}

void closeTrial() {
  rb.sync(); sdFile.truncate(); sdFile.close(); trialOpen = false;
  strcpy(lastTrial, trialName);
  Serial.printf("# SD: %s closed: %lu frames, %lu missed edges, %lu buffer overruns, max buffer %lu bytes\n", trialName,
      (unsigned long)trialFrames, (unsigned long)missedEdges, (unsigned long)sdOverruns, (unsigned long)sdMaxUsed);
  armTrial();
}

void sdService() {
  if (!trialOpen || rxInFlight) return;
  size_t n = rb.bytesUsed(); if (n > sdMaxUsed) sdMaxUsed = n;
  if (n >= 512 && !sdFile.isBusy()) rb.writeOut(512);
  else if ((int32_t)(micros() - lastSaveUs) >= (int32_t)SD_SAVE_US && !sdFile.isBusy()) {   // save point
    uint32_t t = micros(); sdFile.sync(); lastSaveUs = micros();
    if (lastSaveUs - t > maxSaveUs) maxSaveUs = lastSaveUs - t;
  }
  if ((int32_t)(micros() - edgeUs) > (int32_t)TRIAL_GAP_US) closeTrial();          // DAQ stopped
  else if (sdFile.curPosition() + n > SD_FILE_BYTES - 65536) closeTrial();         // file full: next edge opens a new one
}

void dumpFile(const char* name) {                // 'D': send the last closed file over USB (no card reader needed)
  if (trialOpen || !name[0]) { Serial.println("# SD: nothing to dump (recording, or no file closed yet)"); return; }
  FsFile f; if (!f.open(name, O_RDONLY)) { Serial.printf("# SD: cannot open %s\n", name); return; }
  Serial.printf("# DUMP BEGIN %s %lu bytes\n", name, (unsigned long)f.fileSize());
  uint8_t b[512]; int n; while ((n = f.read(b, sizeof b)) > 0) { Serial.write(b, n); wdtFeed(); }
  f.close(); Serial.println("# DUMP END");
}
#endif

void startPods() {
  busA.chan = busB.chan = -1;
  Wire.setClock(100000); Wire1.setClock(100000);   // start-up packets fail at 400 kHz on the long cables; stream at I2C_HZ after
  for (int i = 0; i < NPODS; i++) {
    Pod& p = pods[i];
    p.ok = false; p.fresh = false; p.updates = p.updatesWin = p.emptyReads = p.framesFresh = 0;
    p.q[0] = 1; p.q[1] = p.q[2] = p.q[3] = 0;
    if (!selectChan(*p.bus, p.chan)) { Serial.printf("# %s: mux %s did not answer at 0x70 (ch%d)\n", p.name, p.bus->name, p.chan); continue; }
    p.addr = 0;
    for (uint8_t a : {BNO_ADDR, BNO_ADDR_ALT}) {     // 0x4B first, then 0x4A (Adafruit BNO085)
      p.bus->w->beginTransmission(a);
      if (p.bus->w->endTransmission() == 0) { p.addr = a; break; }
    }
    if (!p.addr) { Serial.printf("# %s: no BNO086 on mux %s ch%d (tried 0x%02X, 0x%02X)\n", p.name, p.bus->name, p.chan, BNO_ADDR, BNO_ADDR_ALT); continue; }
    if (!startPod(p)) { Serial.printf("# %s: answered but sent no quaternion after the start command (mux %s ch%d, addr 0x%02X)\n", p.name, p.bus->name, p.chan, p.addr); continue; }
    p.ok = true;
    p.lastRepUs = p.nextPollUs = micros();
    Serial.printf("# %s: OK (mux %s ch%d, addr 0x%02X, report every %u ms)\n", p.name, p.bus->name, p.chan, p.addr, REPORT_MS);
  }
  Wire.setClock(I2C_HZ); Wire1.setClock(I2C_HZ);
  for (int i = 0; i < NPODS; i++) {          // reports queued while the other pods started: read them away
    if (!pods[i].ok) continue;
    for (int k = 0; k < 30 && readPod(pods[i]) != 0; k++) {}
    pods[i].nextPollUs = micros();
  }
  printHeader();
  lateResyncs = 0; maxLoopUs = 0;
  busA.errors = busB.errors = busA.reads = busB.reads = busA.busyUs = busB.busyUs = 0;
  nextFrameUs = micros() + 100000; lastFrameUs = nextFrameUs - FRAME_US; statUs = micros();
#if USE_SD
  if (!trialOpen)   // 'r' during a recording: keep counting DAQ edges, so frame k stays edge k (the restart shows as missing frames)
#endif
  { frame = 0; edgesDone = edgeCount; missedEdges = 0; }   // frame 0 = first clock edge after start-up
  settleUntilMs = millis() + 1000;            // first frames after start-up catch up on queued reports: keep them out of SD files
}

void printRates(uint32_t winUs) {
  Serial.printf("# Hz:");
  for (int i = 0; i < NPODS; i++) {
    Serial.printf(" %s %.1f", pods[i].name, pods[i].ok ? pods[i].updatesWin * 1e6f / winUs : 0.0f);
    pods[i].updatesWin = 0;
  }
  Serial.printf(" | I2C err A %lu B %lu | read A %lu us B %lu us | bus busy A %.0f%% B %.0f%% | max loop %lu us | late %lu\n",
      (unsigned long)busA.errors, (unsigned long)busB.errors,
      (unsigned long)(busA.xferN ? busA.xferUs / busA.xferN : 0), (unsigned long)(busB.xferN ? busB.xferUs / busB.xferN : 0),
      100.0f * busA.busyUs / winUs, 100.0f * busB.busyUs / winUs, (unsigned long)maxLoopUs, (unsigned long)lateResyncs);
  busA.xferUs = busA.xferN = busB.xferUs = busB.xferN = 0;
#if FRAME_CLOCK
  static uint32_t lastEdges = 0;
  if (edgeCount == lastEdges) Serial.printf("# DAQ clock: NO EDGES on pin %d in the last 2 s (DAQ stopped, or check the counter output and wiring)\n", FRAME_IN_PIN);
  else Serial.printf("# DAQ clock: edges %lu | missed edges %lu | max frame lag after edge %lu us | data packets dropped %lu\n",
      (unsigned long)edgeCount, (unsigned long)missedEdges, (unsigned long)maxEdgeLagUs, (unsigned long)dataDropped);
  lastEdges = edgeCount; maxEdgeLagUs = 0;
#endif
  busA.busyUs = busB.busyUs = 0; maxLoopUs = 0;
}

void printStatus() {
  for (int i = 0; i < NPODS; i++) {
    Pod& p = pods[i];
    Serial.printf("# %s ok=%d updates=%lu empty_reads=%lu fresh_frames=%.1f%%\n", p.name, p.ok,
        (unsigned long)p.updates, (unsigned long)p.emptyReads, frame ? 100.0f * p.framesFresh / frame : 0.0f);
  }
#if USE_SD
  Serial.printf("# SD: card %s (%s, %lu MB free) | %s %s | frames %lu | buffer overruns %lu | max buffer %lu of %lu bytes | longest save %lu us | last closed %s\n",
      sdOk ? "OK" : "MISSING", sdOk ? (sd.fatType() == FAT_TYPE_EXFAT ? "exFAT" : "FAT32") : "-",
      sdOk ? (unsigned long)((uint64_t)sd.freeClusterCount() * sd.bytesPerCluster() >> 20) : 0UL,
      trialOpen ? "recording" : (armed ? "armed, waiting for DAQ edges:" : "not armed"), trialName,
      (unsigned long)trialFrames, (unsigned long)sdOverruns, (unsigned long)sdMaxUsed, (unsigned long)(256 * 512),
      (unsigned long)maxSaveUs, lastTrial[0] ? lastTrial : "-");
  Serial.printf("# SD at power-up: %s\n", bootReport[0] ? bootReport : "-");
#endif
  Serial.printf("# last reset: %s (SRC_SRSR 0x%08lX), watchdog on (2 s)\n",
      (resetCause & (1 << 7)) ? "WATCHDOG (the loop had stopped)" : "power-up / upload / reset", (unsigned long)resetCause);
  Serial.printf("# frames=%lu late_resyncs=%lu I2C_HZ=%lu REPORT_MS=%u (frame %lu us)\n", (unsigned long)frame,
      (unsigned long)lateResyncs, (unsigned long)I2C_HZ, REPORT_MS, (unsigned long)FRAME_US);
}

void setup() {
  resetCause = SRC_SRSR; SRC_SRSR = resetCause;    // read and clear (write 1 to clear)
  Serial.begin(115200);                       // USB: the number is ignored, it always runs at full USB speed
  pinMode(SYNC_PIN, OUTPUT); digitalWrite(SYNC_PIN, LOW);
  pinMode(LED_PIN, OUTPUT);
  Serial1.begin(DATA_BAUD); Serial1.addMemoryForWrite(dataTxMem, sizeof dataTxMem);   // pin 1 -> DAQ P0.0
  delay(1500);                               // BNO086 boot time
  Wire.begin();  Wire.setClock(I2C_HZ);
  Wire1.begin(); Wire1.setClock(I2C_HZ);
  Serial.printf("# SID Lab Teensy 4.1 spine IMU logger (%d pods, 2 muxes)\n", NPODS);
#if FRAME_CLOCK == 1
  pinMode(FRAME_IN_PIN, INPUT_PULLDOWN);       // unconnected pin stays low: no fake frames or trial files
  attachInterrupt(digitalPinToInterrupt(FRAME_IN_PIN), onFrameEdge, RISING);
#elif FRAME_CLOCK == 2
  simClock.begin(onFrameEdge, FRAME_US * 1.00005f);   // a DAQ clock is never exactly the Teensy's: +50 ppm
#endif
#if USE_SD
  sdOk = sd.begin(SdioConfig(FIFO_SDIO));
  if (sdOk) repairFiles();                      // after a power cut: cut files back to their last good frame
  armTrial();
#endif
  startPods();
  watchdogStart();
}

// Frames and the SYNC echo. Called between every pod read, so a frame goes out within ~2 ms of its DAQ edge.
uint32_t syncWidth(uint32_t f) {
  uint32_t k = f % 64;
  if (k == 0) return 4000;
  if (k <= 32) return ((f / 64) >> (k - 1)) & 1 ? 2500 : 1000;
  return SYNC_US;
}

void serviceFrame() {
  wdtFeed();
#if USE_SD
  sdService();
#endif
  uint32_t now = micros();
  if (syncHigh && (now - syncHighUs) >= syncWidthUs) { digitalWrite(SYNC_PIN, LOW); syncHigh = false; lastFallUs = now; }
#if FRAME_CLOCK
  // DAQ clock: one frame per edge, stamped with the edge time. Edges that came during a stall are sent late, one
  // per call, each with its own SYNC pulse. Only past EDGE_Q queued edges is one lost: it skips a frame number, so
  // frame k is always edge k and the PC tools report it as "missing".
  noInterrupts();
  uint32_t ec = edgeCount;
  if (ec - edgesDone > EDGE_Q) { uint32_t lost = ec - edgesDone - EDGE_Q; missedEdges += lost; frame += lost; edgesDone += lost; }
  uint32_t tFrame = edgeT[edgesDone % EDGE_Q];
  interrupts();
  if (ec != edgesDone && !syncHigh && (now - lastFallUs) >= SYNC_US / 2) {   // a low gap the DAQ can see between pulses
    edgesDone++;
#if USE_SD
    if (!trialOpen && armed && (int32_t)(millis() - settleUntilMs) >= 0) { frame = 0; missedEdges = 0; startTrial(); }   // first edge of a DAQ recording = frame 0
#endif
    int32_t lag = (int32_t)(micros() - tFrame);       // not `now`: the edge can land after `now` was taken
    if (lag > (int32_t)maxEdgeLagUs) maxEdgeLagUs = lag;
#else
  if ((int32_t)(now - nextFrameUs) > (int32_t)(5 * FRAME_US)) { nextFrameUs = now; lateResyncs++; }
  if ((int32_t)(now - nextFrameUs) >= 0 && (now - lastFrameUs) >= FRAME_US / 2 && !syncHigh && (now - lastFallUs) >= SYNC_US / 2) {
    nextFrameUs += FRAME_US; uint32_t tFrame = now;
#endif
    lastFrameUs = now;
    syncWidthUs = syncWidth(frame); digitalWrite(SYNC_PIN, HIGH); syncHigh = true; syncHighUs = now;
    char line[700];
    int L = snprintf(line, sizeof line, "F,%lu,%lu", (unsigned long)frame, (unsigned long)tFrame);
    uint8_t freshBits = 0; for (int i = 0; i < NPODS; i++) if (pods[i].fresh) freshBits |= 1 << i;
    sendPacket(frame, tFrame, freshBits);
    for (int i = 0; i < NPODS; i++) {
      Pod& p = pods[i];
      L += snprintf(line + L, sizeof line - L, ",%d,%d,%.5f,%.5f,%.5f,%.5f", p.ok, p.fresh, p.q[0], p.q[1], p.q[2], p.q[3]);
      if (p.fresh) p.framesFresh++;
      p.fresh = false;
    }
    for (int i = 0; i < NPODS; i++)
      L += snprintf(line + L, sizeof line - L, ",%ld", pods[i].ok ? (long)(int32_t)(tFrame - pods[i].lastRepUs) : 0L);
    line[L++] = '\n';
    if (verbose) Serial.write(line, L);
#if USE_SD
    if (trialOpen) { sdWrite(line, L); trialFrames++; }
#endif
    frame++;
    digitalWrite(LED_PIN, (frame / 50) & 1);
  }
}

void loop() {
  wdtFeed();
  loopStartUs = micros();
  // poll each pod only when its next report is due; keep the frame clock running in between
  for (int i = 0; i < NPODS; i++) {          // up to one pod per bus per round, both buses at once
    serviceFrame();
    Pod* a = nextDue(busA); Pod* b = nextDue(busB);
    if (!a && !b) break;
    readPair(a, b);
  }
  serviceFrame();
  uint32_t now = micros();

  // status every 2 s, commands
  if (now - statUs >= 2000000) { printRates(now - statUs); statUs = now; }
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'r') startPods();
    if (c == 's') printStatus();
    if (c == 'q') verbose = false;
    if (c == 'v') verbose = true;
    if (c == 'h') printHeader();             // the PC tools send this when they connect (a Teensy does not reboot then)
#if FRAME_CLOCK == 2                          // stop / start the Teensy frame clock (a gap closes the SD trial; the next one opens frame 0)
    if (c == 'p') { simClock.end(); Serial.println("# frame clock stopped"); }
    if (c == 'g') { simClock.begin(onFrameEdge, FRAME_US * 1.00005f); Serial.println("# frame clock running"); }
#endif
#if TEST_COMMANDS
    if (c == 'H') { Serial.println("# TEST: hanging the loop now"); Serial.flush(); while (1) {} }
    if (c == 'K') { Serial.println("# TEST: reset now without closing the file"); Serial.flush(); delay(50); SCB_AIRCR = 0x05FA0004; }
#endif
#if USE_SD
    if (c == 'D') dumpFile(lastTrial);
    if (c == 'R') dumpFile(repairedName);      // the file repaired at power-up (after a power cut)
#endif
  }
  uint32_t lu = micros() - loopStartUs; if (lu > maxLoopUs) maxLoopUs = lu;
}
