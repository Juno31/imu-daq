// =====================================================================
//  IMU logger - Teensy 4.1 + two Adafruit PCA9546A muxes + six Adafruit BNO085 (three per mux), 100 Hz.
//  Records every frame to the built-in SD card and streams it to the XIAO ESP32-S3 WiFi bridge (Serial2) and USB.
//  Rewritten from scratch for the Adafruit parts (2026-11-28); the PC protocol is unchanged.
//
//  WIRING (pin-level drawing: imu_wireless/hardware/wiring.html)
//   Bus A = Wire1: pin 16 SCL1, pin 17 SDA1 -> Mux A (PCA9546A, 0x70) IN; ch0 T1, ch1 T7, ch2 T12 (ch3 free)
//   Bus B = Wire : pin 19 SCL,  pin 18 SDA  -> Mux B (PCA9546A, 0x70) IN; ch0 L3, ch1 L5, ch2 S2 (ch3 free)
//   STEMMA QT cables: red 3.3 V (Teensy 3V3), black GND. BNO085 at 0x4A (DI pad open). Mux A0-A2 open.
//   pin 8 (TX2) -> XIAO D7 (RX) | pin 7 (RX2) <- XIAO D6 (TX) | VIN (5 V) -> XIAO 5V | GND -> XIAO GND
//   Optional, for the most robust start-up: each BNO085 RST and INT pad, and each mux RST pad, to a free Teensy pin
//   (set IMU_RST / IMU_INT / MUX_RST below). Not needed with STEMMA QT cables only.
//
//  HOW THE IMUS ARE RUN (bno085.h / bno085.cpp, pca9546a.h)
//   - Every IMU has its own state machine: switch the mux channel (read back to verify), find the IMU, reset it, read
//     its start-up messages, ask for the game rotation vector, wait for the first one, then poll it when due.
//   - One short I2C transaction per step, alternating bus A and bus B, so one missing or stuck IMU never stops the
//     others. A failed IMU is tried again every second; one that stops reporting or resets itself is set up again.
//   - Start-up traffic runs at I2C_BOOT_HZ (100 kHz, safe on long cables), streaming at I2C_RUN_HZ (400 kHz).
//   - Teensy's Wire clocks a stuck SDA free by itself and allows the BNO085's long clock stretching.
//
//  FRAMES: the Teensy's own clock makes one frame every FRAME_US. A frame holds each IMU's newest quaternion,
//  whether it is new (fresh) and how old it is. 'S' starts a recording (next frame = frame 0, new SD file), 'E' ends it.
//
//  LINK PROTOCOL (Serial2 both ways; USB after 'b'), little-endian packets:
//    A5 | type u8 | len u16 | payload[len] | Fletcher-16 over type, len and payload (s1, s2)
//    'F' frame : frame u32, t_us u32, ok bits u8, fresh bits u8, npods u8, npods x (w,x,y,z) int16 Q14, npods x age_us i32
//    'T' text  : one line. '#...' log, '@...' machine-readable (@info @stat @pod @scan @rec @dump @pong)
//    'D' chunk : SD file bytes: offset u32, then data          ('B' = bridge status, added by the ESP32)
//   PC -> Teensy on Serial2: 'C' packets, payload = command characters (framed: the ESP32's boot log on its TX pin (D6)
//   can never be taken for a command). On USB, plain characters work too (Arduino Serial Monitor).
//
//  COMMANDS: i info | p ping | s status per IMU | h CSV header | r restart all IMUs | k scan the muxes (not while
//            recording) | S start recording | E end | D send the last SD file (n = ack 4096 bytes, x = abort)
//            R send the file repaired at power-up | b / t USB packets / text | v / q frame lines on / off (text mode)
//
//  SD / USB text, one line per frame:  F,frame,t_us, per IMU ok,fresh,w,x,y,z, then per IMU age_us
//  BOARD: Teensy 4.1, USB Type "Serial". No extra library (SdFat comes with Teensyduino).
// =====================================================================
#include <Wire.h>
#include <stdarg.h>
#include "bno085.h"

// ---------------- settings ----------------
#ifndef FRAME_PERIOD_US
#define FRAME_PERIOD_US 10000        // 100 Hz frames (a native BNO085 rate; 8333 = 120 Hz also works at 400 kHz)
#endif
#ifndef REPORT_US
#define REPORT_US 10000              // IMU report interval = the frame period. Measured: asking 9000 gives 200 Hz (the
                                     // BNO085 rounds up to its next rate), twice the bus traffic and two reports per packet
#endif
#ifndef I2C_RUN_HZ
#define I2C_RUN_HZ 400000            // BNO085 maximum
#endif
#ifndef I2C_BOOT_HZ
#define I2C_BOOT_HZ 100000           // reset / start-up messages / Set Feature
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
#define FW_VERSION "2.0"

const uint32_t FRAME_US = FRAME_PERIOD_US;
const int LED_PIN = 13;
// optional wires (-1 = not connected), in IMU order T1 T7 T12 L3 L5 S2
const int8_t IMU_INT[6] = {-1, -1, -1, -1, -1, -1};
const int8_t IMU_RST[6] = {-1, -1, -1, -1, -1, -1};
const int8_t MUX_RST[2] = {-1, -1};                       // Mux A, Mux B

// ---------------- buses and IMUs ----------------
I2cBus busA = {&Wire1, "A", {}, I2C_RUN_HZ, I2C_BOOT_HZ};
I2cBus busB = {&Wire, "B", {}, I2C_RUN_HZ, I2C_BOOT_HZ};
Bno085 imus[] = {
  {"T1", &busA, 0, IMU_INT[0], IMU_RST[0]}, {"T7", &busA, 1, IMU_INT[1], IMU_RST[1]}, {"T12", &busA, 2, IMU_INT[2], IMU_RST[2]},
  {"L3", &busB, 0, IMU_INT[3], IMU_RST[3]}, {"L5", &busB, 1, IMU_INT[4], IMU_RST[4]}, {"S2", &busB, 2, IMU_INT[5], IMU_RST[5]},
};
const int NIMU = sizeof(imus) / sizeof(imus[0]);
static_assert(NIMU <= 8, "ok/fresh bits are one byte");

uint32_t frame = 0, statUs = 0, maxLoopUs = 0, loopStartUs = 0;
bool verbose = true, usbBinary = false;
volatile uint32_t edgeCount = 0;
const uint32_t EDGE_Q = 16;                                // frame ticks kept: the loop may stall ~150 ms without losing one
volatile uint32_t edgeT[EDGE_Q];
uint32_t edgesDone = 0, missedEdges = 0;
IntervalTimer frameClock;
void onFrameTick() { edgeT[edgeCount % EDGE_Q] = micros(); edgeCount++; }
bool recording = false, startPending = false;
uint32_t recFrames = 0;
uint32_t bootMs = 0;

// ---------------- link packets ----------------
static uint8_t linkTxMem[16384];
uint32_t linkDropped = 0, usbDropped = 0, linkBadRx = 0, linkRxOk = 0;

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
void say(const char* fmt, ...) {
  char b[480];
  va_list ap; va_start(ap, fmt); int n = vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
  if (n < 0) return;
  if (n >= (int)sizeof b) n = sizeof b - 1;
  while (n && (b[n - 1] == '\n' || b[n - 1] == '\r')) n--;
  linkPkt('T', (const uint8_t*)b, n, true);
  if (!usbBinary) { Serial.write(b, n); Serial.write('\n'); }
}

// "@pod T1 bus=A ch=0 addr=4A state=ok" whenever an IMU's state changes (the GUI's connection check reads these)
void podLine(Bno085& m) {
  char a[4]; if (m.addr) snprintf(a, sizeof a, "%02X", m.addr); else strcpy(a, "-");
  say("@pod %s bus=%s ch=%d addr=%s state=%s", m.name, m.bus->name, m.ch, a, m.reason);
  static const char* const human[][2] = {
    {"ok", "streaming"}, {"nomux", "mux does not answer at 0x70 (or the channel did not switch)"},
    {"noimu", "no BNO085 at 0x4A or 0x4B behind this channel"}, {"nostart", "answers but did not start streaming"},
    {"lost", "stopped reporting (or reset itself); setting it up again"}};
  for (auto& h : human) if (!strcmp(h[0], m.reason)) say("# %s (mux %s ch%d): %s", m.name, m.bus->name, m.ch, h[1]);
}

// ---------------- frames ----------------
void sendFrame(uint32_t fr, uint32_t t, uint8_t freshBits) {
  uint8_t b[11 + NIMU * 12]; int n = 0; uint8_t okBits = 0;
  memcpy(b + n, &fr, 4); n += 4; memcpy(b + n, &t, 4); n += 4;
  for (int i = 0; i < NIMU; i++) if (imus[i].ok()) okBits |= 1 << i;
  b[n++] = okBits; b[n++] = freshBits; b[n++] = NIMU;
  for (int i = 0; i < NIMU; i++) for (int k = 0; k < 4; k++) { int16_t v = lroundf(imus[i].q[k] * 16384.0f); memcpy(b + n, &v, 2); n += 2; }
  for (int i = 0; i < NIMU; i++) { int32_t a = imus[i].ok() ? (int32_t)(t - imus[i].lastRepUs) : 0; memcpy(b + n, &a, 4); n += 4; }
  linkPkt('F', b, n, false);
}

int headerLine(char* b, int n) {
  int L = snprintf(b, n, "F,frame,t_us");
  for (int i = 0; i < NIMU; i++) { const char* m = imus[i].name; L += snprintf(b + L, n - L, ",%s_ok,%s_fresh,%s_w,%s_x,%s_y,%s_z", m, m, m, m, m, m); }
  for (int i = 0; i < NIMU; i++) L += snprintf(b + L, n - L, ",%s_age_us", imus[i].name);
  return L;
}
void printHeader() { char b[600]; headerLine(b, sizeof b); say("# columns: %s", b); }

// ---------------- watchdog: a hang resets the Teensy after ~2 s ----------------
uint32_t resetCause = 0;
void watchdogStart() {
  CCM_CCGR5 |= CCM_CCGR5_WDOG3(3);
  noInterrupts();
  WDOG3_CNT = 0xD928C520;
  while (!(WDOG3_CS & (1 << 11))) {}
  WDOG3_WIN = 0;
  WDOG3_TOVAL = 65000;                                     // ~2 s at the 32.768 kHz low-power clock
  WDOG3_CS = (1 << 13) | (1 << 8) | (1 << 7) | (1 << 5);
  while (!(WDOG3_CS & (1 << 10))) {}
  interrupts();
}
inline void wdtFeed() { WDOG3_CNT = 0xB480A602; }

#include "sd_log.h"

// ---------------- status ----------------
void printInfo() {
  char pl[220]; int L = 0; pl[0] = 0;
  for (int i = 0; i < NIMU; i++)
    L += snprintf(pl + L, sizeof pl - L, "%s%s:%s%d:%02X:%d", i ? "," : "", imus[i].name, imus[i].bus->name, imus[i].ch, imus[i].addr, imus[i].ok());
  say("@info fw=%s ver=%s frame_us=%lu report_us=%lu npods=%d pods=%s sd=%d link_baud=%lu i2c=%lu", FW_NAME, FW_VERSION,
      (unsigned long)FRAME_US, (unsigned long)Bno085::reportUs, NIMU, pl, USE_SD ? 1 : 0, (unsigned long)LINK_BAUD, (unsigned long)I2C_RUN_HZ);
}

void printStat(uint32_t winUs) {
  char b[460]; int L = snprintf(b, sizeof b, "@stat frame=%lu rec=%d recframes=%lu", (unsigned long)frame, recording ? 1 : 0, (unsigned long)recFrames);
#if USE_SD
  L += snprintf(b + L, sizeof b - L, " sd=%s file=%s ovr=%lu dump=%d free_mb=%lu", sdOk ? "ok" : "missing",
      trialOpen ? trialName : (lastTrial[0] ? lastTrial : "-"), (unsigned long)sdOverruns, dumping ? 1 : 0, (unsigned long)sdFreeMb);
#else
  L += snprintf(b + L, sizeof b - L, " sd=off");
#endif
  L += snprintf(b + L, sizeof b - L, " hz=");
  for (int i = 0; i < NIMU; i++) {
    L += snprintf(b + L, sizeof b - L, "%s%s:%.1f", i ? "," : "", imus[i].name, imus[i].reportsWin * 1e6f / winUs);
    imus[i].reportsWin = 0;
  }
  L += snprintf(b + L, sizeof b - L, " ok=");
  for (int i = 0; i < NIMU; i++) L += snprintf(b + L, sizeof b - L, "%d", imus[i].ok() ? 1 : 0);
  L += snprintf(b + L, sizeof b - L, " i2c_err=%lu,%lu missed=%lu link_drop=%lu link_bad=%lu link_rx=%lu maxloop=%lu up_s=%lu",
      (unsigned long)busA.errors, (unsigned long)busB.errors, (unsigned long)missedEdges, (unsigned long)linkDropped,
      (unsigned long)linkBadRx, (unsigned long)linkRxOk, (unsigned long)maxLoopUs, (unsigned long)(millis() / 1000));
  say("%s", b);
  maxLoopUs = 0;
}

void printStatus() {
  for (int i = 0; i < NIMU; i++) {
    Bno085& m = imus[i];
    say("# %s mux %s ch%d addr 0x%02X: %s | reports %lu, accuracy %u | starts %lu, resets %lu | I2C errors %lu | polls %lu (%lu empty)"
        " | last start: failed in %s, %u boot packets, reset msg %s, feature ack %s, last packet ch%d len %u",
        m.name, m.bus->name, m.ch, m.addr, m.reason, (unsigned long)m.reports, m.accuracy, (unsigned long)m.starts,
        (unsigned long)m.resets, (unsigned long)m.errors, (unsigned long)m.polls, (unsigned long)m.emptyPolls,
        m.failedIn, m.bootPkts, m.sawReset ? "yes" : "no", m.sawFeature ? "yes" : "no", m.lastChan == 0xFF ? -1 : m.lastChan, m.lastLen);
    if (m.lastLen) {
      char hx[80]; int H = 0;
      for (int k = 0; k < min((int)m.lastLen, 20); k++) H += snprintf(hx + H, sizeof hx - H, "%02X ", m.lastHead[k]);
      say("#   %s last packet (header said %u bytes): %s", m.name, m.lastHdrLen, hx);
    }
  }
  for (I2cBus* b : {&busA, &busB})
    say("# bus %s: %lu transfers, %lu errors, mux errors %lu, clock %lu Hz", b->name, (unsigned long)b->transfers,
        (unsigned long)b->errors, (unsigned long)b->mux.errors, (unsigned long)b->hz);
#if USE_SD
  say("# SD: card %s (%s) | %s %s | longest save %lu us | last closed %s | at power-up: %s",
      sdOk ? "OK" : "MISSING", sdOk ? (sd.fatType() == FAT_TYPE_EXFAT ? "exFAT" : "FAT32") : "-",
      trialOpen ? "recording" : (armed ? "armed:" : "not armed"), trialName, (unsigned long)maxSaveUs,
      lastTrial[0] ? lastTrial : "-", bootReport[0] ? bootReport : "-");
#endif
  say("# last reset: %s (SRC_SRSR 0x%08lX)", (resetCause & (1 << 7)) ? "WATCHDOG (the loop had stopped)" : "power-up / upload / reset",
      (unsigned long)resetCause);
}

// 'k': what answers on every mux channel (wiring check). Stops the IMUs for a moment; they start again by themselves.
void scanMuxes() {
  for (I2cBus* b : {&busA, &busB}) {
    b->speed(b->bootHz);
    if (!b->mux.present()) { say("@scan bus=%s mux=none", b->name); say("# bus %s: no mux at 0x70", b->name); continue; }
    char line[160]; int L = snprintf(line, sizeof line, "@scan bus=%s mux=ok", b->name);
    for (uint8_t c = 0; c < 4; c++) {
      wdtFeed();
      if (!b->mux.verify(c)) { L += snprintf(line + L, sizeof line - L, " ch%u=switch-failed", c); continue; }
      char found[40] = ""; int F = 0;
      for (uint8_t a = 0x08; a < 0x78; a++) {                // 1-byte reads, never empty writes (see bno085.cpp)
        if (a == b->mux.addr) continue;
        b->w->requestFrom(a, (uint8_t)1);
        bool ack = b->w->available() == 1;
        while (b->w->available()) b->w->read();
        if (ack) F += snprintf(found + F, sizeof found - F, "%s%02X", F ? "+" : "", a);
      }
      L += snprintf(line + L, sizeof line - L, " ch%u=%s", c, F ? found : "-");
    }
    b->mux.off();
    say("%s", line);
  }
  uint32_t now = micros();
  for (int i = 0; i < NIMU; i++) imus[i].restart(now);
}

// ---------------- recording ----------------
void beginRec() {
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
    case 'p': say("@pong rx=%lu", (unsigned long)linkRxOk); break;
    case 's': printStatus(); break;
    case 'h': printHeader(); break;
    case 'r': { say("# restarting all IMUs"); uint32_t now = micros(); for (int i = 0; i < NIMU; i++) imus[i].restart(now); break; }
    case 'k': if (recording) say("# scan: not while recording"); else scanMuxes(); break;
    case 'S':
#if USE_SD
      if (recording) say("@rec already file=%s", trialOpen ? trialName : "-");
#else
      if (recording) say("@rec already file=-");
#endif
      else startPending = true;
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

// PC -> Teensy on Serial2: 'C' packets only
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
      linkRxOk++;
      if (type == 'C') for (uint16_t i = 0; i < len; i++) handleCmd((char)buf[i], false);
      return;
  }
}

// ---------------- main ----------------
void setup() {
  resetCause = SRC_SRSR; SRC_SRSR = resetCause;
  Serial.begin(115200);
  Serial2.begin(LINK_BAUD); Serial2.addMemoryForWrite(linkTxMem, sizeof linkTxMem);
  pinMode(LED_PIN, OUTPUT);
  for (I2cBus* b : {&busA, &busB}) {
    b->w->begin();
    b->speed(b->bootHz);
    b->mux.w = b->w;
    b->mux.rstPin = MUX_RST[b == &busA ? 0 : 1];
    b->mux.begin();
  }
  Bno085::reportUs = REPORT_US;
  Bno085::onState = podLine;
  say("# Teensy 4.1 IMU logger %s %s: %d x BNO085 on 2 x PCA9546A, %lu Hz frames", FW_NAME, FW_VERSION, NIMU,
      (unsigned long)(1000000UL / FRAME_US));
#if USE_SD
  sdOk = sd.begin(SdioConfig(FIFO_SDIO));
  if (sdOk) { repairFiles(); sdFreeMb = (uint64_t)sd.freeClusterCount() * sd.bytesPerCluster() >> 20; }
  else say("# SD: no card (recordings are saved on the PC only)");
  armTrial();
#endif
  uint32_t now = micros();
  for (int i = 0; i < NIMU; i++) imus[i].begin(now, 300000 + i * 20000);   // the BNO085s need ~100 ms after power-up
  bootMs = millis();
  frameClock.begin(onFrameTick, FRAME_US);
  printInfo();
  printHeader();
  statUs = micros();
  watchdogStart();
}

// one frame per clock tick, stamped with the tick time; ticks that came during a stall are sent late, one per call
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
  if (startPending && millis() - bootMs > 1000) { startPending = false; beginRec(); }
  uint8_t freshBits = 0; for (int i = 0; i < NIMU; i++) if (imus[i].fresh && imus[i].ok()) freshBits |= 1 << i;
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
    for (int i = 0; i < NIMU; i++) {
      Bno085& m = imus[i];
      L += snprintf(line + L, sizeof line - L, ",%d,%d,%.5f,%.5f,%.5f,%.5f", m.ok(), (freshBits >> i) & 1, m.q[0], m.q[1], m.q[2], m.q[3]);
    }
    for (int i = 0; i < NIMU; i++)
      L += snprintf(line + L, sizeof line - L, ",%ld", imus[i].ok() ? (long)(int32_t)(tFrame - imus[i].lastRepUs) : 0L);
    line[L++] = '\n';
    if (text) Serial.write(line, L);
#if USE_SD
    if (toSd) { sdWrite(line, L); trialFrames++; }
#endif
  }
  for (int i = 0; i < NIMU; i++) imus[i].fresh = false;
  if (recording) recFrames++;
  frame++;
  digitalWrite(LED_PIN, recording ? (frame / 12) & 1 : (frame / 50) & 1);   // fast blink = recording
}

// one IMU step on this bus (round robin over the IMUs whose step is due)
void serviceBus(I2cBus& b) {
  uint32_t now = micros();
  for (int k = 1; k <= NIMU; k++) {
    int i = (b.rr + k) % NIMU;
    if (imus[i].bus != &b) continue;
    if (imus[i].step(now)) { b.rr = i; return; }
  }
}

void loop() {
  wdtFeed();
  loopStartUs = micros();
  serviceBus(busA);
  serviceFrame();
  serviceBus(busB);
  serviceFrame();
#if USE_SD
  dumpService();
#endif
  uint32_t now = micros();
  if (now - statUs >= 1000000) { printStat(now - statUs); statUs = now; }
  while (Serial2.available()) linkRx(Serial2.read());
  while (Serial.available()) handleCmd(Serial.read(), true);
  if (usbBinary && !Serial.dtr()) usbBinary = false;
  uint32_t lu = micros() - loopStartUs; if (lu > maxLoopUs) maxLoopUs = lu;
}
