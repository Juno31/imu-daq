// =====================================================================
//  IMU wireless logger - Teensy 4.1: 6 x BNO085 / BNO086 (game rotation vector) through 2 muxes, 120 Hz.
//  Records every frame to the built-in SD card and streams it to a XIAO ESP32-S3 WiFi bridge (Serial2) and USB.
//  Based on firmware/teensy_spine_imu (second set); the NI-DAQ parts (SYNC pin, P0.0 data line) are removed.
//
//  WIRING (pin-level drawing: imu_wireless/hardware/wiring.html)
//   Bus A = Wire1: pin 16 SCL1 (yellow), pin 17 SDA1 (blue) -> Mux A (0x70): ch0 T1, ch1 T7, ch2 T12 (ch3 free)
//   Bus B = Wire : pin 19 SCL  (yellow), pin 18 SDA  (blue) -> Mux B (0x70): ch0 L3, ch1 L5, ch2 S2 (ch3 free)
//   Red = 3.3 V, black = GND. Adafruit BNO085 at 0x4A (SparkFun BNO086 at 0x4B also found, per pod).
//   pin 8 (TX2) -> XIAO D8 (RX) | pin 7 (RX2) <- XIAO D9 (TX) | VIN (5 V) -> XIAO 5V | GND -> XIAO GND
//   Teensy pins are 3.3 V only; the XIAO's pins are 3.3 V too, so the UART needs no level shifter.
//
//  HOW IT WORKS
//   - The Teensy's own clock makes one frame every FRAME_US (120 Hz), always: the PC sees live data at any time.
//   - 'S' starts a recording: the next frame is frame 0 and opens a new file on the SD card (TRIAL001.CSV, ...).
//     'E' ends it. A recording keeps going if the WiFi drops; the PC stops it when it is back.
//   - The SD file is the full copy. The PC saves what arrives over WiFi and can fetch the SD file ('D') to fill gaps.
//   - Failures: a pod or bus that stops answering is retried slowly (the others keep running); a hang resets the
//     Teensy after 2 s (watchdog); an SD file left open by a power cut is repaired at power-up.
//
//  LINK PROTOCOL (Serial2 at LINK_BAUD both ways; USB after the 'b' command), little-endian packets:
//    A5 | type u8 | len u16 | payload[len] | Fletcher-16 over type, len and payload (s1, s2)
//    'F' frame : frame u32, t_us u32, ok bits u8, fresh bits u8, npods u8, npods x (w,x,y,z) int16 Q14, npods x age_us i32
//    'T' text  : one line, no newline. '#...' = log for people, '@...' = machine-readable (@info @stat @rec @dump)
//    'D' chunk : SD file bytes: offset u32, then data
//    'B' bridge: text, added by the ESP32 (WiFi status)
//   PC -> Teensy on Serial2: 'C' packets, payload = command characters (framed, so the ESP32's boot messages on
//   its pins can never be taken for a command). On USB, plain characters work too (Arduino Serial Monitor).
//
//  COMMANDS: i info | s pod status | h CSV header | r restart pods | S start recording | E end recording
//            D send the last recorded SD file (each 'n' from the PC confirms DUMP_ACK bytes; x aborts)
//            R send the file repaired at power-up | b USB sends packets | t USB sends text (default) | v / q frame lines on / off
//
//  OUTPUT on the SD card (and as USB text), one line per frame:
//    F,frame,t_us, then per pod: ok,fresh,w,x,y,z, then per pod: age_us
//
//  BOARD: Teensy 4.1, USB Type "Serial". No extra library (SdFat comes with Teensyduino).
// =====================================================================
#include <Wire.h>
#include <stdarg.h>

// ---------------- settings ----------------
#ifndef I2C_CLOCK
#define I2C_CLOCK 400000
#endif
#ifndef FRAME_PERIOD_US
#define FRAME_PERIOD_US 8333         // 8333 = 120 Hz (tested), 10000 = 100 Hz. Also sets the pod report rate (1 ms faster)
#endif
#ifndef LINK_BAUD
#define LINK_BAUD 1000000            // Serial2 <-> ESP32. Must match esp32_wifi_bridge.ino
#endif
#ifndef SD_LOG
#define SD_LOG 1
#endif
#if SD_LOG && defined(__IMXRT1062__)
#define USE_SD 1
#include "SdFat.h"
#include "RingBuf.h"
#else
#define USE_SD 0
#endif
#define FW_NAME "teensy_imu_wifi"
#define FW_VERSION "1.0"

const uint32_t I2C_HZ    = I2C_CLOCK; // streaming; BNO086 max 400 kHz. Pods are started at 100 kHz (see startPods)
const uint32_t FRAME_US  = FRAME_PERIOD_US;
const uint16_t REPORT_MS = FRAME_US / 1000 - 1;    // 8333 us -> 7 ms: pods report a little faster than the frames
const int      LED_PIN   = 13;
const uint8_t  MUX_ADDR  = 0x70;
const uint8_t  BNO_ADDR  = 0x4A;     // tried first (Adafruit BNO085 default)
const uint8_t  BNO_ADDR_ALT = 0x4B;  // then this (SparkFun BNO086)
const uint8_t  GRV_PACKET = 33;      // 4 header + 5 timestamp + 2 x 12 game-rotation-vector bytes: two queued reports
#ifndef CONT_GAP_US
#define CONT_GAP_US 200              // pause before reading the next piece of a long packet (see finishPod)
#endif
const int      PKT_BUF   = 256;

struct Bus { TwoWire* w; const char* name; int8_t chan; uint32_t errors; uint32_t reads; uint32_t busyUs; uint8_t rr;
             uint16_t errRun; uint32_t holdUntilUs; uint32_t xferUs, xferN; };
struct Rx { IMXRT_LPI2C_t* port; uint8_t buf[PKT_BUF]; int want, got; bool done, err; };
Bus busA = {&Wire1, "A", -1, 0, 0, 0};
Bus busB = {&Wire, "B", -1, 0, 0, 0};

struct Pod {
  const char* name; Bus* bus; uint8_t chan;
  bool ok; bool fresh; float q[4];
  uint32_t lastRepUs, nextPollUs, updates, updatesWin, emptyReads, framesFresh;
  uint16_t errRun;
  uint8_t seq2;
  uint8_t addr;
};
Pod pods[] = {
  {"T1", &busA, 0}, {"T7", &busA, 1}, {"T12", &busA, 2},
  {"L3", &busB, 0}, {"L5", &busB, 1}, {"S2", &busB, 2},
};
const int NPODS = sizeof(pods) / sizeof(pods[0]);
static_assert(NPODS <= 8, "ok/fresh bits are one byte");

uint32_t frame = 0, lastFrameUs = 0, statUs = 0, maxLoopUs = 0, loopStartUs = 0;
bool verbose = true, usbBinary = false;
volatile uint32_t edgeCount = 0, edgeUs = 0;    // frame clock ticks (IntervalTimer)
const uint32_t EDGE_Q = 16;                     // ticks kept: the loop can stall ~130 ms (SD save) without losing a frame
volatile uint32_t edgeT[EDGE_Q];
uint32_t edgesDone = 0, missedEdges = 0, maxEdgeLagUs = 0;
uint32_t settleUntilMs = 0;                     // no recording starts until the pods have settled after start-up
IntervalTimer frameClock;
void onFrameTick() { uint32_t t = micros(); edgeT[edgeCount % EDGE_Q] = t; edgeUs = t; edgeCount++; }

// recording state (with or without an SD card)
bool recording = false, startPending = false;
uint32_t recFrames = 0, recMissed0 = 0;

// ---------------- link packets ----------------
static uint8_t linkTxMem[16384];                // Serial2 transmit buffer: frames never wait for the ESP32
uint32_t linkDropped = 0, usbDropped = 0, linkBadRx = 0;

template <class S> bool putPkt(S& s, uint8_t type, const uint8_t* p, uint16_t n, bool block) {
  uint8_t h[4] = {0xA5, type, (uint8_t)n, (uint8_t)(n >> 8)};
  uint8_t s1 = 0, s2 = 0;
  for (int i = 1; i < 4; i++) { s1 += h[i]; s2 += s1; }
  for (int i = 0; i < n; i++) { s1 += p[i]; s2 += s1; }
  if (!block && s.availableForWrite() < n + 6) return false;
  uint8_t c[2] = {s1, s2};
  s.write(h, 4); s.write(p, n); s.write(c, 2);
  return true;
}
void linkPkt(uint8_t type, const uint8_t* p, uint16_t n, bool block) {
  if (!putPkt(Serial2, type, p, n, block)) linkDropped++;
  if (usbBinary && !putPkt(Serial, type, p, n, false)) usbDropped++;
}

// One status / log line: to the link as a 'T' packet, and to USB as text (or a packet in binary mode).
void say(const char* fmt, ...) {
  char b[480];
  va_list ap; va_start(ap, fmt); int n = vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
  if (n < 0) return;
  if (n >= (int)sizeof b) n = sizeof b - 1;
  while (n && (b[n - 1] == '\n' || b[n - 1] == '\r')) n--;
  linkPkt('T', (const uint8_t*)b, n, true);     // text is rare and important (@rec): wait for room
  if (!usbBinary) { Serial.write(b, n); Serial.write('\n'); }
}

void sendFrame(uint32_t fr, uint32_t t, uint8_t freshBits) {
  uint8_t b[11 + NPODS * 12]; int n = 0; uint8_t okBits = 0;
  memcpy(b + n, &fr, 4); n += 4; memcpy(b + n, &t, 4); n += 4;
  for (int i = 0; i < NPODS; i++) if (pods[i].ok) okBits |= 1 << i;
  b[n++] = okBits; b[n++] = freshBits; b[n++] = NPODS;
  for (int i = 0; i < NPODS; i++) for (int k = 0; k < 4; k++) { int16_t v = lroundf(pods[i].q[k] * 16384.0f); memcpy(b + n, &v, 2); n += 2; }
  for (int i = 0; i < NPODS; i++) { int32_t a = pods[i].ok ? (int32_t)(t - pods[i].lastRepUs) : 0; memcpy(b + n, &a, 4); n += 4; }
  linkPkt('F', b, n, false);                    // never block: the frame is still on SD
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

// ---------------- one report in one transfer (unchanged from teensy_spine_imu) ----------------
int finishPod(Pod& p, uint8_t* buf, int n, uint32_t t0);
uint16_t lastPktLen = 0;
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

int finishPod(Pod& p, uint8_t* buf, int n, uint32_t t0) {
  Bus& b = *p.bus;
  uint16_t len = (uint16_t)(buf[0] | (buf[1] << 8)) & 0x7FFF;
  bool fragment = buf[1] & 0x80;
  uint8_t channel = buf[2];
  lastPktLen = len;
  if (len == 0) { b.busyUs += micros() - t0; return 0; }
  if (len > 512) { b.errors++; b.busyUs += micros() - t0; return -1; }
  int have = n < (int)len ? n : (int)len;
  int duds = 0;
  while (have < (int)len) {
    delayMicroseconds(CONT_GAP_US);                   // BNO086 answers zeros to a read that comes right after another
    int want = (int)len - have + 4; if (want > 128) want = 128;
    b.w->requestFrom(p.addr, (uint8_t)want);
    int m = b.w->available();
    b.reads++;
    if (m < 4) { b.errors++; break; }
    uint8_t h0 = b.w->read(), h1 = b.w->read(); b.w->read(); b.w->read();
    if (((h0 | (h1 << 8)) & 0x7FFF) == 0) {
      while (b.w->available()) b.w->read();
      if (++duds > 5) { b.errors++; break; }
      continue;
    }
    for (int i = 0; i < m - 4; i++) { uint8_t v = b.w->read(); if (have < (int)len) { if (have < PKT_BUF) buf[have] = v; have++; } }
  }
  b.busyUs += micros() - t0;
  if (fragment || channel != 3) return 0;
  int end = have < PKT_BUF ? have : PKT_BUF;
  bool got = false;
  for (int i = 4; i < end;) {
    uint8_t id = buf[i];
    if (id == 0xFB || id == 0xFA) { i += 5; continue; }
    if (id == 0x08 && i + 12 <= end) {
      int16_t qi = (int16_t)(buf[i + 4] | buf[i + 5] << 8), qj = (int16_t)(buf[i + 6] | buf[i + 7] << 8);
      int16_t qk = (int16_t)(buf[i + 8] | buf[i + 9] << 8), qr = (int16_t)(buf[i + 10] | buf[i + 11] << 8);
      const float s = 1.0f / 16384.0f;
      p.q[0] = qr * s; p.q[1] = qi * s; p.q[2] = qj * s; p.q[3] = qk * s;
      got = true; i += 12; continue;
    }
    break;
  }
  return got ? 1 : 0;
}

const uint16_t ERR_LIMIT = 10;
const uint32_t POD_RETRY_US = 200000, BUS_HOLD_US = 1000000;
void afterRead(Pod& p, int r) {
  uint32_t now = micros();
  Bus& b = *p.bus;
  if (r < 0) {
    if (++b.errRun == ERR_LIMIT) { b.holdUntilUs = now + BUS_HOLD_US; say("# bus %s: %u errors in a row, pausing it 1 s", b.name, ERR_LIMIT); }
    if (++p.errRun >= ERR_LIMIT) {
      if (p.errRun == ERR_LIMIT) say("# %s: no answer (%u errors in a row), retrying every 0.2 s", p.name, ERR_LIMIT);
      p.nextPollUs = now + POD_RETRY_US;
      return;
    }
  } else {
    if (p.errRun >= ERR_LIMIT) say("# %s: answering again", p.name);
    p.errRun = 0; b.errRun = 0;
  }
  if (r == 1) {
    p.fresh = true; p.updates++; p.updatesWin++; p.lastRepUs = now;
    p.nextPollUs = now + (uint32_t)REPORT_MS * 700;
  } else {
    if (r == 0) p.emptyReads++;
    p.nextPollUs = now + 300;
  }
}

Pod* nextDue(Bus& b) {
  uint32_t now = micros();
  if (b.errRun >= ERR_LIMIT && (int32_t)(now - b.holdUntilUs) < 0) return nullptr;
  for (int k = 1; k <= NPODS; k++) {
    int i = (b.rr + k) % NPODS; Pod& p = pods[i];
    if (p.bus != &b || !p.ok || (int32_t)(now - p.nextPollUs) < 0) continue;
    b.rr = i; return &p;
  }
  return nullptr;
}

// Non-blocking read on one bus, straight on the Teensy 4 LPI2C registers (Wire would block until done).
IMXRT_LPI2C_t* portOf(Bus& b) { return b.w == &Wire ? &IMXRT_LPI2C1 : b.w == &Wire1 ? &IMXRT_LPI2C3 : &IMXRT_LPI2C4; }

void rxStart(Rx& r, Bus& b, uint8_t addr, int n) {
  r.port = portOf(b); r.want = n; r.got = 0; r.done = r.err = false;
  r.port->MSR = 0x00007F00;
  r.port->MTDR = LPI2C_MTDR_CMD_START | (addr << 1) | 1;
  r.port->MTDR = LPI2C_MTDR_CMD_RECEIVE | (n - 1);
  r.port->MTDR = LPI2C_MTDR_CMD_STOP;
}

void rxPoll(Rx& r, uint32_t t0) {
  IMXRT_LPI2C_t* pt = r.port;
  while ((pt->MFSR >> 16) & 7) { uint32_t d = pt->MRDR; if (!(d & LPI2C_MRDR_RXEMPTY) && r.got < PKT_BUF) r.buf[r.got++] = d; }
  uint32_t st = pt->MSR;
  if ((st & (LPI2C_MSR_NDF | LPI2C_MSR_ALF | LPI2C_MSR_FEF | LPI2C_MSR_PLTF)) || micros() - t0 > 5000) {
    pt->MCR |= LPI2C_MCR_RTF | LPI2C_MCR_RRF;
    pt->MTDR = LPI2C_MTDR_CMD_STOP;
    r.err = r.done = true; return;
  }
  if (r.got >= r.want && (st & LPI2C_MSR_SDF)) r.done = true;
}

void serviceFrame();
bool rxInFlight = false;                       // sdService waits while set: a card save would time out the reads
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
      if (rx[k].done && !rx[k].err) { pp[k]->bus->xferUs += micros() - t0; pp[k]->bus->xferN++; }
    }
    serviceFrame();
  }
  rxInFlight = false;
  for (int k = 0; k < 2; k++) {
    if (!act[k]) continue;
    Bus& bus = *pp[k]->bus; int r;
    if (rx[k].err || rx[k].got < 4) { bus.errors++; bus.busyUs += micros() - t0; r = -1; }
    else r = finishPod(*pp[k], rx[k].buf, rx[k].got, t0);
    afterRead(*pp[k], r);
  }
}

// ---------------- watchdog ----------------
const uint16_t WDT_TICKS = 65000;            // ~2 s at the 32.768 kHz low-power clock
uint32_t resetCause = 0;
void watchdogStart() {
  CCM_CCGR5 |= CCM_CCGR5_WDOG3(3);
  noInterrupts();
  WDOG3_CNT = 0xD928C520;
  while (!(WDOG3_CS & (1 << 11))) {}
  WDOG3_WIN = 0;
  WDOG3_TOVAL = WDT_TICKS;
  WDOG3_CS = (1 << 13) | (1 << 8) | (1 << 7) | (1 << 5);
  while (!(WDOG3_CS & (1 << 10))) {}
  interrupts();
}
inline void wdtFeed() { WDOG3_CNT = 0xB480A602; }

// ---------------- pod start-up (unchanged from teensy_spine_imu) ----------------
bool startPodOnce(Pod& p, uint32_t waitMs);
bool startPod(Pod& p) {
  if (startPodOnce(p, 400)) return true;
  static uint8_t seq1 = 0;
  Bus& b = *p.bus;
  uint8_t rst[5] = {5, 0, 1, seq1++, 1};
  b.w->beginTransmission(p.addr); b.w->write(rst, sizeof rst);
  if (b.w->endTransmission() != 0) return false;
  uint32_t t0 = millis();
  while (millis() - t0 < 300) { wdtFeed(); delay(10); }
  for (int k = 0; k < 2; k++) if (startPodOnce(p, 800)) return true;
  return false;
}

bool startPodOnce(Pod& p, uint32_t waitMs) {
  Bus& b = *p.bus;
  uint32_t t0 = millis(); int empty = 0;
  while (millis() - t0 < 400 && empty < 3) { wdtFeed(); readPod(p); empty = lastPktLen == 0 ? empty + 1 : 0; delay(2); }
  uint32_t iv = (uint32_t)REPORT_MS * 1000;
  uint8_t cmd[21] = {21, 0, 2, 0,
                     0xFD, 0x08, 0, 0, 0,
                     (uint8_t)iv, (uint8_t)(iv >> 8), (uint8_t)(iv >> 16), (uint8_t)(iv >> 24),
                     0, 0, 0, 0, 0, 0, 0, 0};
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

int headerLine(char* b, int n) {
  int L = snprintf(b, n, "F,frame,t_us");
  for (int i = 0; i < NPODS; i++) L += snprintf(b + L, n - L, ",%s_ok,%s_fresh,%s_w,%s_x,%s_y,%s_z",
      pods[i].name, pods[i].name, pods[i].name, pods[i].name, pods[i].name, pods[i].name);
  for (int i = 0; i < NPODS; i++) L += snprintf(b + L, n - L, ",%s_age_us", pods[i].name);
  return L;
}

void printHeader() { char b[600]; headerLine(b, sizeof b); say("# columns: %s", b); }

#if USE_SD
// ---------------- SD card: one file per recording ----------------
// The next file is created and pre-allocated while idle ("armed"), so 'S' only flips a flag. Frames go into a RAM
// ring buffer; one 512-byte sector is written whenever the card is not busy, so the card's occasional 10-100 ms
// erase pauses never block the frame loop.
const uint64_t SD_FILE_BYTES = 256ULL << 20;    // pre-allocated per file: ~70 min at 120 frames/s
SdFs sd; FsFile sdFile;
RingBuf<FsFile, 256 * 512> rb;                  // 128 KB = ~4 s of frames
bool sdOk = false, armed = false, trialOpen = false;
char trialName[16] = "", lastTrial[16] = "";
uint32_t trialFrames = 0, sdOverruns = 0, sdMaxUsed = 0;
const uint32_t SD_SAVE_US = 1000000;           // save the file every second: a power cut loses at most ~1 s
uint32_t lastSaveUs = 0, maxSaveUs = 0;
char bootReport[160] = "", repairedName[32] = "";
uint32_t sdFreeMb = 0;                        // at power-up (counting free space can take seconds on FAT32)

// ---- repair after a power cut (runs at power-up, before the pods start) ----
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
      if (!started) {
        if (strncmp(line, "F,frame,t_us", 12) != 0) return 0;
        commas = k; started = true;
      } else {
        if (line[0] != 'F' || line[1] != ',' || k != commas) return good;
        char* e; long fr = strtol(line + 2, &e, 10); uint32_t t = strtoul(e + 1, nullptr, 10);
        if (lastF >= 0 && (fr <= lastF || fr > lastF + 2000 || (uint32_t)(t - lastT) > 30000000)) return good;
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
    if (keep == 0) { f.remove(); removed++; continue; }
    if (keep != size) { f.truncate(keep); fixed++; if (!first[0]) strcpy(first, nm); strcpy(repairedName, nm); }
    else f.truncate(size);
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
    say("# SD: cannot create %s", trialName); sdFile.close(); return;
  }
  static uint8_t zeros[512];
  if (sdFile.write(zeros, sizeof zeros) != sizeof zeros || !sdFile.sync() || !sdFile.seekSet(0)) {
    say("# SD: cannot prepare %s", trialName); sdFile.close(); return;
  }
  rb.begin(&sdFile);
  armed = true;
}

void sdWrite(const char* s, size_t n) {
  if (rb.bytesFree() < n) { sdOverruns++; return; }   // never block: count it (the frame is still on the link)
  rb.write(s, n);
}

void startTrial() {
  lastSaveUs = micros();
  trialOpen = true; trialFrames = 0; sdOverruns = 0; sdMaxUsed = 0;
  char b[600]; int L = headerLine(b, sizeof b); b[L++] = '\n'; sdWrite(b, L);
}

void closeTrial() {
  rb.sync(); sdFile.truncate(); sdFile.close(); trialOpen = false;
  strcpy(lastTrial, trialName);
  say("# SD: %s closed: %lu frames, %lu buffer overruns, max buffer %lu bytes", trialName,
      (unsigned long)trialFrames, (unsigned long)sdOverruns, (unsigned long)sdMaxUsed);
  armTrial();
}

void sdService() {
  if (!trialOpen || rxInFlight) return;
  size_t n = rb.bytesUsed(); if (n > sdMaxUsed) sdMaxUsed = n;
  if (n >= 512 && !sdFile.isBusy()) rb.writeOut(512);
  else if ((int32_t)(micros() - lastSaveUs) >= (int32_t)SD_SAVE_US && !sdFile.isBusy()) {
    uint32_t t = micros(); sdFile.sync(); lastSaveUs = micros();
    if (lastSaveUs - t > maxSaveUs) maxSaveUs = lastSaveUs - t;
  }
  if (sdFile.curPosition() + n > SD_FILE_BYTES - 65536) {      // file full (~70 min): go on in the next file
    closeTrial();
    if (armed) { startTrial(); say("@rec next file=%s", trialName); }
  }
}

// ---- 'D': send a closed file to the PC in 'D' packets, paced by the PC's 'n' acknowledgements ----
// Sending runs a little in every loop, so the frames and the live stream keep going during a download.
const uint32_t DUMP_ACK = 4096, DUMP_WIN = 16384, DUMP_CHUNK = 240, DUMP_TIMEOUT_MS = 5000;
FsFile dumpF; bool dumping = false, dumpUsb = false;
uint32_t dumpSize = 0, dumpSent = 0, dumpAcked = 0, dumpAckMs = 0;
char dumpName[32] = "";

void dumpStart(const char* name, bool usb) {
  if (dumping) { say("@dump busy file=%s", dumpName); return; }
  if (!name[0]) { say("@dump none reason=no-file"); return; }
  if (trialOpen && !strcmp(name, trialName)) { say("@dump none reason=recording"); return; }
  if (!dumpF.open(name, O_RDONLY)) { say("@dump none reason=cannot-open file=%s", name); return; }
  strncpy(dumpName, name, sizeof dumpName - 1);
  dumpSize = dumpF.fileSize(); dumpSent = dumpAcked = 0; dumpAckMs = millis(); dumping = true; dumpUsb = usb;
  say("@dump begin file=%s bytes=%lu ack=%lu", dumpName, (unsigned long)dumpSize, (unsigned long)DUMP_ACK);
}

void dumpEnd(const char* how) {
  dumpF.close(); dumping = false;
  say("@dump %s file=%s bytes=%lu", how, dumpName, (unsigned long)dumpSent);
}

void dumpService() {
  if (!dumping) return;
  if (dumpAcked >= dumpSize) { dumpEnd("end"); return; }
  if (millis() - dumpAckMs > DUMP_TIMEOUT_MS) { dumpEnd("timeout"); return; }
  for (int k = 0; k < 4 && dumpSent < dumpSize && dumpSent - dumpAcked < DUMP_WIN; k++) {
    int room = dumpUsb ? Serial.availableForWrite() : Serial2.availableForWrite();
    if (room < (int)(DUMP_CHUNK + 1024)) return;           // keep room for the frames
    uint8_t b[4 + DUMP_CHUNK];
    memcpy(b, &dumpSent, 4);
    int n = dumpF.read(b + 4, DUMP_CHUNK);
    if (n <= 0) { dumpEnd("error"); return; }
    if (dumpUsb) putPkt(Serial, 'D', b, 4 + n, true); else putPkt(Serial2, 'D', b, 4 + n, true);
    dumpSent += n;
  }
}

void dumpAck() {
  if (!dumping) return;
  dumpAcked += DUMP_ACK; if (dumpAcked > dumpSize) dumpAcked = dumpSize;
  dumpAckMs = millis();
}
#endif

void startPods() {
  busA.chan = busB.chan = -1;
  Wire.setClock(100000); Wire1.setClock(100000);   // start-up packets fail at 400 kHz on the long cables
  for (int i = 0; i < NPODS; i++) {
    Pod& p = pods[i];
    p.ok = false; p.fresh = false; p.updates = p.updatesWin = p.emptyReads = p.framesFresh = 0;
    p.q[0] = 1; p.q[1] = p.q[2] = p.q[3] = 0;
    if (!selectChan(*p.bus, p.chan)) { say("# %s: mux %s did not answer at 0x70 (ch%d)", p.name, p.bus->name, p.chan); continue; }
    p.addr = 0;
    for (uint8_t a : {BNO_ADDR, BNO_ADDR_ALT}) {
      p.bus->w->beginTransmission(a);
      if (p.bus->w->endTransmission() == 0) { p.addr = a; break; }
    }
    if (!p.addr) { say("# %s: no BNO08x on mux %s ch%d (tried 0x%02X, 0x%02X)", p.name, p.bus->name, p.chan, BNO_ADDR, BNO_ADDR_ALT); continue; }
    if (!startPod(p)) { say("# %s: answered but sent no quaternion after the start command (mux %s ch%d, addr 0x%02X)", p.name, p.bus->name, p.chan, p.addr); continue; }
    p.ok = true;
    p.lastRepUs = p.nextPollUs = micros();
    say("# %s: OK (mux %s ch%d, addr 0x%02X, report every %u ms)", p.name, p.bus->name, p.chan, p.addr, REPORT_MS);
  }
  Wire.setClock(I2C_HZ); Wire1.setClock(I2C_HZ);
  for (int i = 0; i < NPODS; i++) {
    if (!pods[i].ok) continue;
    for (int k = 0; k < 30 && readPod(pods[i]) != 0; k++) {}
    pods[i].nextPollUs = micros();
  }
  maxLoopUs = 0;
  busA.errors = busB.errors = busA.reads = busB.reads = busA.busyUs = busB.busyUs = 0;
  statUs = micros();
  if (!recording) { edgesDone = edgeCount; missedEdges = 0; }   // 'r' while recording: keep the frame numbers going
  settleUntilMs = millis() + 1000;            // the first frames catch up on queued reports: no recording starts yet
}

void printInfo() {
  char pl[200]; int L = 0; pl[0] = 0;
  for (int i = 0; i < NPODS; i++)
    L += snprintf(pl + L, sizeof pl - L, "%s%s:%s%d:%02X:%d", i ? "," : "", pods[i].name, pods[i].bus->name, pods[i].chan, pods[i].addr, pods[i].ok);
  say("@info fw=%s ver=%s frame_us=%lu npods=%d pods=%s sd=%d link_baud=%lu", FW_NAME, FW_VERSION, (unsigned long)FRAME_US,
       NPODS, pl, USE_SD ? 1 : 0, (unsigned long)LINK_BAUD);
}

// machine-readable status, every second
void printStat(uint32_t winUs) {
  char b[460]; int L = snprintf(b, sizeof b, "@stat frame=%lu rec=%d recframes=%lu", (unsigned long)frame, recording ? 1 : 0, (unsigned long)recFrames);
#if USE_SD
  L += snprintf(b + L, sizeof b - L, " sd=%s file=%s ovr=%lu dump=%d free_mb=%lu",
      sdOk ? "ok" : "missing", trialOpen ? trialName : (lastTrial[0] ? lastTrial : "-"), (unsigned long)sdOverruns, dumping ? 1 : 0,
      (unsigned long)sdFreeMb);
#else
  L += snprintf(b + L, sizeof b - L, " sd=off");
#endif
  L += snprintf(b + L, sizeof b - L, " hz=");
  for (int i = 0; i < NPODS; i++) {
    L += snprintf(b + L, sizeof b - L, "%s%s:%.1f", i ? "," : "", pods[i].name, pods[i].ok ? pods[i].updatesWin * 1e6f / winUs : 0.0f);
    pods[i].updatesWin = 0;
  }
  L += snprintf(b + L, sizeof b - L, " ok=");
  for (int i = 0; i < NPODS; i++) L += snprintf(b + L, sizeof b - L, "%d", pods[i].ok ? 1 : 0);
  L += snprintf(b + L, sizeof b - L, " i2c_err=%lu,%lu missed=%lu link_drop=%lu link_bad=%lu maxloop=%lu up_s=%lu",
      (unsigned long)busA.errors, (unsigned long)busB.errors, (unsigned long)missedEdges, (unsigned long)linkDropped,
      (unsigned long)linkBadRx, (unsigned long)maxLoopUs, (unsigned long)(millis() / 1000));
  say("%s", b);
  maxLoopUs = 0;
}

void printStatus() {
  for (int i = 0; i < NPODS; i++) {
    Pod& p = pods[i];
    say("# %s ok=%d addr=0x%02X updates=%lu empty_reads=%lu fresh_frames=%.1f%%", p.name, p.ok, p.addr,
        (unsigned long)p.updates, (unsigned long)p.emptyReads, frame ? 100.0f * p.framesFresh / frame : 0.0f);
  }
#if USE_SD
  say("# SD: card %s (%s) | %s %s | longest save %lu us | last closed %s | at power-up: %s",
      sdOk ? "OK" : "MISSING", sdOk ? (sd.fatType() == FAT_TYPE_EXFAT ? "exFAT" : "FAT32") : "-",
      trialOpen ? "recording" : (armed ? "armed:" : "not armed"), trialName, (unsigned long)maxSaveUs,
      lastTrial[0] ? lastTrial : "-", bootReport[0] ? bootReport : "-");
#endif
  say("# last reset: %s (SRC_SRSR 0x%08lX), watchdog on (2 s)",
      (resetCause & (1 << 7)) ? "WATCHDOG (the loop had stopped)" : "power-up / upload / reset", (unsigned long)resetCause);
}

// ---------------- recording ----------------
void beginRec() {                              // called at a frame: this frame becomes frame 0
  frame = 0; recording = true; recFrames = 0; missedEdges = 0;
#if USE_SD
  if (sdOk && !armed && !trialOpen) armTrial();
  if (armed && !trialOpen) startTrial();
  say("@rec start file=%s sd=%s", trialOpen ? trialName : "-", sdOk ? "ok" : "missing");
#else
  say("@rec start file=- sd=off");
#endif
}

void endRec() {
  startPending = false;
  if (!recording) { say("@rec idle"); return; }
  recording = false;
  char nm[16] = "-";
#if USE_SD
  if (trialOpen) { strcpy(nm, trialName); closeTrial(); }
#endif
  say("@rec stop file=%s frames=%lu missed=%lu", nm, (unsigned long)recFrames, (unsigned long)missedEdges);
}

void handleCmd(char c, bool fromUsb) {
  switch (c) {
    case 'i': printInfo(); break;
    case 's': printStatus(); break;
    case 'h': printHeader(); break;
    case 'r': startPods(); printInfo(); break;
    case 'S':
#if USE_SD
      if (recording) say("@rec already file=%s", trialOpen ? trialName : "-");
#else
      if (recording) say("@rec already file=-");
#endif
      else startPending = true;               // starts at the next frame once the pods have settled
      break;
    case 'E': endRec(); break;
    case 'b': if (fromUsb) { usbBinary = true; printInfo(); } break;
    case 't': if (fromUsb) usbBinary = false; break;
    case 'v': verbose = true; break;
    case 'q': verbose = false; break;
#if USE_SD
    case 'D': dumpStart(lastTrial, fromUsb && usbBinary); break;
    case 'R': dumpStart(repairedName, fromUsb && usbBinary); break;
    case 'n': dumpAck(); break;
    case 'x': if (dumping) dumpEnd("aborted"); break;
#endif
    default: break;
  }
}

// PC -> Teensy on Serial2: 'C' packets only (see the header).
void linkRx(uint8_t c) {
  static uint8_t st = 0, type = 0, buf[32], s1 = 0, s2 = 0, c1 = 0;
  static uint16_t len = 0, got = 0;
  switch (st) {
    case 0: if (c == 0xA5) { st = 1; s1 = s2 = 0; } return;
    case 1: type = c; s1 += c; s2 += s1; st = 2; return;
    case 2: len = c; s1 += c; s2 += s1; st = 3; return;
    case 3: len |= c << 8; s1 += c; s2 += s1; got = 0;
            if (len > sizeof buf) { linkBadRx++; st = 0; } else st = len ? 4 : 5; return;
    case 4: buf[got++] = c; s1 += c; s2 += s1; if (got == len) st = 5; return;
    case 5: c1 = c; st = 6; return;
    case 6:
      st = 0;
      if (c1 != s1 || c != s2) { linkBadRx++; return; }
      if (type == 'C') for (uint16_t i = 0; i < len; i++) handleCmd((char)buf[i], false);
      return;
  }
}

void setup() {
  resetCause = SRC_SRSR; SRC_SRSR = resetCause;
  Serial.begin(115200);                       // USB: the number is ignored, it always runs at full USB speed
  Serial2.begin(LINK_BAUD); Serial2.addMemoryForWrite(linkTxMem, sizeof linkTxMem);   // pins 7 / 8 <-> ESP32
  pinMode(LED_PIN, OUTPUT);
  delay(1500);                               // BNO08x boot time
  Wire.begin();  Wire.setClock(I2C_HZ);
  Wire1.begin(); Wire1.setClock(I2C_HZ);
  say("# Teensy 4.1 wireless IMU logger %s %s (%d pods, 2 muxes)", FW_NAME, FW_VERSION, NPODS);
  frameClock.begin(onFrameTick, FRAME_US);
#if USE_SD
  sdOk = sd.begin(SdioConfig(FIFO_SDIO));
  if (sdOk) { repairFiles(); sdFreeMb = (uint64_t)sd.freeClusterCount() * sd.bytesPerCluster() >> 20; }
  else say("# SD: no card (recordings are saved on the PC only)");
  armTrial();
#endif
  startPods();
  printInfo();
  printHeader();
  watchdogStart();
}

// One frame per clock tick, stamped with the tick time. Ticks that came during a stall are sent late, one per call.
// Only past EDGE_Q queued ticks is one lost: it skips a frame number, so the PC reports it as missing.
void serviceFrame() {
  wdtFeed();
#if USE_SD
  sdService();
#endif
  noInterrupts();
  uint32_t ec = edgeCount;
  if (ec - edgesDone > EDGE_Q) { uint32_t lost = ec - edgesDone - EDGE_Q; missedEdges += lost; frame += lost; edgesDone += lost; }
  uint32_t tFrame = edgeT[edgesDone % EDGE_Q];
  interrupts();
  if (ec == edgesDone) return;
  edgesDone++;
  if (startPending && (int32_t)(millis() - settleUntilMs) >= 0) { startPending = false; beginRec(); }
  int32_t lag = (int32_t)(micros() - tFrame);
  if (lag > (int32_t)maxEdgeLagUs) maxEdgeLagUs = lag;
  lastFrameUs = micros();
  uint8_t freshBits = 0; for (int i = 0; i < NPODS; i++) if (pods[i].fresh) freshBits |= 1 << i;
  sendFrame(frame, tFrame, freshBits);
  bool text = verbose && !usbBinary;
#if USE_SD
  bool toSd = recording && trialOpen;
#else
  bool toSd = false;
#endif
  if (text || toSd) {
    char line[600];
    int L = snprintf(line, sizeof line, "F,%lu,%lu", (unsigned long)frame, (unsigned long)tFrame);
    for (int i = 0; i < NPODS; i++)
      L += snprintf(line + L, sizeof line - L, ",%d,%d,%.5f,%.5f,%.5f,%.5f", pods[i].ok, pods[i].fresh, pods[i].q[0], pods[i].q[1], pods[i].q[2], pods[i].q[3]);
    for (int i = 0; i < NPODS; i++)
      L += snprintf(line + L, sizeof line - L, ",%ld", pods[i].ok ? (long)(int32_t)(tFrame - pods[i].lastRepUs) : 0L);
    line[L++] = '\n';
    if (text) Serial.write(line, L);
#if USE_SD
    if (toSd) { sdWrite(line, L); trialFrames++; }
#endif
  }
  for (int i = 0; i < NPODS; i++) { if (pods[i].fresh) pods[i].framesFresh++; pods[i].fresh = false; }
  if (recording) recFrames++;
  frame++;
  digitalWrite(LED_PIN, recording ? (frame / 15) & 1 : (frame / 60) & 1);   // fast blink = recording
}

void loop() {
  wdtFeed();
  loopStartUs = micros();
  for (int i = 0; i < NPODS; i++) {          // up to one pod per bus per round, both buses at once
    serviceFrame();
    Pod* a = nextDue(busA); Pod* b = nextDue(busB);
    if (!a && !b) break;
    readPair(a, b);
  }
  serviceFrame();
#if USE_SD
  dumpService();
#endif
  uint32_t now = micros();
  if (now - statUs >= 1000000) { printStat(now - statUs); statUs = now; }
  while (Serial2.available()) linkRx(Serial2.read());
  while (Serial.available()) handleCmd(Serial.read(), true);
  if (usbBinary && !Serial.dtr()) usbBinary = false;     // the PC closed the USB port: back to text
  uint32_t lu = micros() - loopStartUs; if (lu > maxLoopUs) maxLoopUs = lu;
}
