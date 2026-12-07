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
//   RESET WIRES (set IMU_RST / MUX_RST / BUS_PWR below; -1 = not wired, everything else still works):
//   - each BNO085 RST pad -> pins 2 3 4 (T1 T7 T12) and 5 6 9 (L3 L5 S2): hard reset of one IMU, even one that no
//     longer answers on I2C. Used automatically on every retry.
//   - each mux RST pad -> pin 20 (A) / 21 (B): all channels off, the mux's I2C state cleared.
//   - power switch per bus -> pin 22 (A) / 23 (B): P-MOSFET (e.g. AO3401A) between Teensy 3V3 and the red wire to
//     the mux, gate to the pin through 1 kOhm and to GND through 100 kOhm (on by default; pin high = off). Cuts the
//     power of the mux and its three IMUs: clears any stuck chip.
//
//  HOW THE IMUS ARE RUN (bno085.h / bno085.cpp, pca9546a.h)
//   - Every IMU has its own state machine: switch the mux channel (read back to verify), find the IMU, reset it, read
//     its start-up messages, ask for the game rotation vector, wait for the first one, then poll it when due.
//   - One short I2C transaction per step, alternating bus A and bus B, so one missing or stuck IMU never stops the
//     others. A failed IMU is tried again every second; one that stops reporting or resets itself is set up again.
//   - Start-up traffic runs at I2C_BOOT_HZ (100 kHz, safe on long cables), streaming at I2C_RUN_HZ (400 kHz;
//     "#S1" / "#S2" / "#S4" = 100 / 200 / 400 kHz until the next power-up, to test the wiring).
//   - An IMU lost through I2C errors is looked for again without a reset, for 30 s, so a contact fault does not
//     cost its heading (2.4 / 2.6, see bno085.h). "@pod ... state=lost why=i2c|silent|selfreset", then
//     "state=ok kept=1|0 reset=none|self|host|unknown down_ms=N" say what happened.
//   - Teensy's Wire allows the BNO085's long clock stretching. A stuck SDA is clocked free by busRecover() (#R, boot).
//
//  FRAMES: the Teensy's own clock makes one frame every FRAME_US. A frame holds each IMU's newest quaternion,
//  whether it is new (fresh) and how old it is. 'S' starts a recording (next frame = frame 0, new SD file), 'E' ends it.
//
//  LINK PROTOCOL (Serial2 both ways; USB after 'b'), little-endian packets:
//    A5 | type u8 | len u16 | payload[len] | Fletcher-16 over type, len and payload (s1, s2)
//    'F' frame : frame u32, t_us u32, ok bits u8, fresh bits u8, npods u8, npods x (w,x,y,z) int16 Q14, npods x age_us i32
//    'T' text  : one line. '#...' log, '@...' machine-readable (@info @stat @pod @scan @rec @dump @pong)
//    'X' extras: sent just before its frame when extras are on: frame u32, npods u8, acc-new bits u8, gyro-new bits u8,
//                per IMU ax ay az (int16 Q8 m/s^2), gx gy gz (int16 Q9 rad/s). Sent with every frame; the values are
//                the newest sample (EXTRAS_US, 50 Hz) and the new bits say which frames got a new one.
//    'M' magnet: while the magnetometer comparison is on ("#V"), sent just before every frame in which at least one IMU
//                has a new rotation vector or field sample (not with every frame): frame u32, npods u8,
//                rotation-vector-new bits u8, field-new bits u8, per IMU rotation vector w x y z (int16 Q14), its accuracy
//                estimate (int16 Q12 rad), magnetic field x y z (int16 Q4 uT), status u8 (bits 1:0 rotation vector
//                accuracy, bits 3:2 magnetometer calibration accuracy; 0 unreliable .. 3 high). Every IMU's newest
//                sample; the new bits say whose are new in this frame. (The ESP-NOW bridge sends 'M' on its reliable
//                channel, so over the dongle it can reach the PC after its frame: the PC matches by frame number.)
//    'D' chunk : SD file bytes: offset u32, then data          ('B' = bridge status, added by the ESP32)
//   PC -> Teensy on Serial2: 'C' packets, payload = command characters (framed: the ESP32's boot log on its TX pin (D6)
//   can never be taken for a command). On USB, plain characters work too (Arduino Serial Monitor).
//
//  COMMANDS: a / A extras on / off: also stream accelerometer + gyroscope at EXTRAS_US (the PC switches them on before
//            every recording and off after it; not while recording)
//            i info | p ping | s status per IMU | h CSV header | r restart all IMUs | k scan the muxes (not while
//            recording) | S start recording | E end | D send the last SD file (n = ack 4096 bytes, x = abort)
//            R send the file repaired at power-up | b / t USB packets / text | v / q frame lines on / off (text mode)
//            #Fnnn send TRIALnnn.CSV (any closed file, e.g. #F007; firmware 2.3, @info fetch=1; same n / x as D)
//  RESETS (answered with "@reset what=... target=... event=... by=..."; refused while recording or sending an SD
//  file unless '!' follows the '#', e.g. "#!Pa"):
//            #Ra / #Rb I2C bus recovery: up to 9 SCL clocks until SDA is released, then START + STOP (no wires needed)
//            #L0..#L5 one IMU (RST pin, else soft reset), #La all | #Ma / #Mb mux | #Pa / #Pb power-cycle a bus
//            #T reboot the Teensy | #A1 / #A0 automatic resets on / off | #? show what is wired (@info)
//            #S1 / #S2 / #S4 streaming I2C clock 100 / 200 / 400 kHz (both buses; back to I2C_RUN_HZ at power-up)
//  MAGNETOMETER COMPARISON (firmware 2.5; answered with "@mag us=N", then @info and the columns; not while recording):
//            #V0 off (as at power-up) | #V1 / #V5 / #V9 also stream every BNO085's rotation vector (the fusion WITH the
//            magnetometer) and its calibrated magnetic field at 10 / 50 / 100 Hz. The game rotation vector stays the
//            orientation of the frames; the rotation vector only rides along ('M' packets, extra SD columns), so the
//            two can be compared in the same recording. Every extra report costs bus time: "@stat ... hz=" shows
//            whether the quaternions still come at the frame rate, "mhz=" the rate of the rotation vectors.
//  AUTOMATIC (AUTO_RESET), gentlest step first, a reset only for the part that shows the fault (2.6):
//  - one IMU: looked for without a reset for 30 s (bno085.h), then hard-reset (RST wired) / soft-reset.
//  - a bus with none of its IMUs running: bus recovery after 2 s and then every 5 s (SCL clocks: resets nothing, also
//    while recording). A mux reset only when the mux itself does not answer on a free bus (after 5, 20, 60 s). A power
//    cycle only after 60 s, and only when the bus is still stuck low or none of its IMUs has a heading left to lose
//    (all were reset already and still do not start); with IMUs still waiting un-reset, not before 5 min. At most
//    three (the 2nd 2 min, the 3rd 4 min after the one before), then the bus is left alone until one of its IMUs
//    runs again. Mux resets and power cycles not while recording (AUTO_RESET_REC 0).
//  - Teensy restart: IMUs that are still running are taken over without a reset ("@pod .. kept=1 .. boot=1").
//  FAULT LOGGING (firmware 2.7; it only reports, nothing behaves differently):
//  - "@pod .. state=ok kept=.. reset=.. down_ms=N nomux=N noimu=N errs=N" (after a loss): looks at which the mux did
//    not answer (Teensy-to-mux cable / its power), looks at which the mux answered but the IMU did not (mux-to-IMU
//    cable / the IMU without power), I2C errors while it was down.
//  - "@imuid T1 cause=N sw=a.b.c" after every start that cost the heading: the BNO085's own reset cause (SH-2 Product
//    ID Response): 1 power-on reset = its 3.3 V dropped out, 2 internal (reset command), 3 watchdog, 4 RST pin, 5 other.
//  - optional supply monitor: a wire from mux A's 3.3 V pad to pin 14 (A0), mux B's to pin 15 (A1). Read every loop,
//    RELATIVE TO THE TEENSY'S OWN 3.3 V (the ADC reference), so it shows the drop over the cable and contacts to the
//    mux, not a sag of the Teensy's supply itself. "@stat .. vmin=A:3291,B:-" = lowest mV in the last second (- = no
//    wire: a pin that never read above 2.5 V); "@vdip bus=A min_mv=N ms=N" after every dip below VDIP_PCT % (dips
//    shorter than one loop, ~0.1-2 ms, can be missed). Not wired = nothing changes.
//  Bus recovery also runs once per bus at power-up, before Wire.begin(), when SDA is found held low: after a Teensy
//  reset in the middle of a read, a BNO085 (or the mux) may still be sending a 0 bit and holds SDA low until it gets
//  the rest of its clocks; no START is possible until then.
//
//  SD / USB text, one line per frame:  F,frame,t_us, per IMU ok,fresh,w,x,y,z, then per IMU age_us
//  (with extras on, then per IMU ax,ay,az [m/s^2], gx,gy,gz [rad/s], acc_new, gyr_new)
//  (with the magnetometer comparison on, then per IMU mw,mx,my,mz rotation vector, rv_err [rad], bx,by,bz [uT],
//   rv_acc, mag_acc [0..3], rv_new, mag_new)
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
#ifndef EXTRAS_US
#define EXTRAS_US 20000              // accelerometer + gyroscope report interval while extras are on: 50 Hz. At 10000
                                     // (100 Hz, firmware 2.1) the six IMUs' quaternions fell to ~64 Hz: every I2C
                                     // transfer blocks the loop, so the two buses do not run in parallel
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
#define FW_VERSION "2.7"
#ifndef BUS_PWR_ON
#define BUS_PWR_ON LOW               // gate level that switches the bus on (P-MOSFET: low)
#endif
#ifndef BUS_OFF_MS
#define BUS_OFF_MS 300               // power off this long: the boards' capacitors drain, every chip starts clean
#endif
#ifndef AUTO_RESET
#define AUTO_RESET 1
#endif
#ifndef VMON_A
#define VMON_A 14                    // A0 <- mux A's 3.3 V pad (optional wire, 2.7; -1 = never read)
#endif
#ifndef VMON_B
#define VMON_B 15                    // A1 <- mux B's 3.3 V pad
#endif
#ifndef VDIP_PCT
#define VDIP_PCT 90                  // a dip = below this % of 3.3 V (lab choice, not a datasheet value)
#endif
#ifndef AUTO_RESET_REC
#define AUTO_RESET_REC 0             // 1 = automatic mux resets / power cycles also while recording
#endif

const uint32_t FRAME_US = FRAME_PERIOD_US;
const int LED_PIN = 13;
// optional wires (-1 = not connected), in IMU order T1 T7 T12 L3 L5 S2
const int8_t IMU_INT[6] = {-1, -1, -1, -1, -1, -1};
const int8_t IMU_RST[6] = {2, 3, 4, 5, 6, 9};             // BNO085 RST pads
const int8_t MUX_RST[2] = {20, 21};                       // Mux A, Mux B RST pads
const int8_t BUS_PWR[2] = {22, 23};                       // power switch gate of bus A, bus B
const uint8_t BUS_SDA[2] = {17, 18}, BUS_SCL[2] = {16, 19};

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
bool autoReset = AUTO_RESET;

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
  char b[960];                                             // < the bridge's 1024-byte packet limit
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
  // lost: why (i2c / silent / selfreset). ok after a loss: kept=1 it was never reset (same heading), else who reset it
  static const char* const rb[] = {"none", "self", "host", "unknown"};
  if (!strcmp(m.reason, "lost")) say("@pod %s bus=%s ch=%d addr=%s state=lost why=%s", m.name, m.bus->name, m.ch, a, m.lostWhy);
  else if (!strcmp(m.reason, "ok") && m.cameBack)      // boot=1: still running after a Teensy restart, taken over as it was
    say("@pod %s bus=%s ch=%d addr=%s state=ok kept=%d reset=%s down_ms=%lu nomux=%u noimu=%u errs=%lu%s", m.name, m.bus->name,
        m.ch, a, m.headingKept ? 1 : 0, rb[m.resetBy & 3], (unsigned long)m.downMs, (unsigned)m.muxMiss, (unsigned)m.imuMiss,
        (unsigned long)m.downErrs, m.bootKept ? " boot=1" : "");
  else say("@pod %s bus=%s ch=%d addr=%s state=%s", m.name, m.bus->name, m.ch, a, m.reason);
  static const char* const human[][2] = {
    {"ok", "streaming"}, {"nomux", "mux does not answer at 0x70 (or the channel did not switch)"},
    {"noimu", "no BNO085 at 0x4A or 0x4B behind this channel"}, {"nostart", "answers but did not start streaming"},
    {"lost", "stopped reporting (or reset itself); setting it up again"}, {"reset", "its bus is being power-cycled"}};
  for (auto& h : human) if (!strcmp(h[0], m.reason)) say("# %s (mux %s ch%d): %s", m.name, m.bus->name, m.ch, h[1]);
}

// ---------------- frames ----------------
void sendExtras(uint32_t fr, uint8_t accBits, uint8_t gyrBits) {
  uint8_t b[7 + NIMU * 12]; int n = 0;
  memcpy(b, &fr, 4); n = 4;
  b[n++] = NIMU; b[n++] = accBits; b[n++] = gyrBits;
  for (int i = 0; i < NIMU; i++) { memcpy(b + n, imus[i].acc, 6); n += 6; memcpy(b + n, imus[i].gyr, 6); n += 6; }
  linkPkt('X', b, n, false);
}

void sendMag(uint32_t fr, uint8_t rvBits, uint8_t magBits) {
  uint8_t b[7 + NIMU * 17]; int n = 0;                  // per IMU: 8 quaternion + 2 estimate + 6 field + 1 status
  memcpy(b, &fr, 4); n = 4;
  b[n++] = NIMU; b[n++] = rvBits; b[n++] = magBits;
  for (int i = 0; i < NIMU; i++) {
    memcpy(b + n, imus[i].qm, 8); n += 8; memcpy(b + n, &imus[i].rvErr, 2); n += 2; memcpy(b + n, imus[i].mag, 6); n += 6;
    b[n++] = (imus[i].rvAcc & 3) | (imus[i].magAcc & 3) << 2;
  }
  linkPkt('M', b, n, false);
}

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
  if (Bno085::extras)
    for (int i = 0; i < NIMU; i++) { const char* m = imus[i].name;
      L += snprintf(b + L, n - L, ",%s_ax,%s_ay,%s_az,%s_gx,%s_gy,%s_gz,%s_acc_new,%s_gyr_new", m, m, m, m, m, m, m, m); }
  if (Bno085::magUs)
    for (int i = 0; i < NIMU; i++) { const char* m = imus[i].name;
      L += snprintf(b + L, n - L, ",%s_mw,%s_mx,%s_my,%s_mz,%s_rv_err,%s_bx,%s_by,%s_bz,%s_rv_acc,%s_mag_acc,%s_rv_new,%s_mag_new",
                    m, m, m, m, m, m, m, m, m, m, m, m); }
  return L;
}
const int HEADER_MAX = 2000;                               // the longest header line (extras + magnetometer: ~1500)
// the header is longer than one text packet (say(): 960 characters): sent in pieces, cut at commas
void printHeader() {
  static char b[HEADER_MAX];
  int L = headerLine(b, sizeof b), i = 0, part = 0;
  while (i < L) {
    int e = min(L, i + 900);
    if (e < L) while (e > i && b[e] != ',') e--;
    char keep = b[e]; b[e] = 0;
    say(part++ ? "# columns+ %s" : "# columns: %s", b + i);
    b[e] = keep; i = e;
  }
}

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
#if !USE_SD
const bool dumping = false;
#endif

// "@imuid T1 cause=1 sw=3.2.13": the BNO085's answer to the Product ID Request after a start (2.7)
void causeLine(Bno085& m) {
  say("@imuid %s cause=%u sw=%u.%u.%u", m.name, (unsigned)m.resetCause, (unsigned)m.swMajor, (unsigned)m.swMinor, (unsigned)m.swPatch);
}

// ---------------- supply monitor (optional wires, 2.7) ----------------
const int8_t VMON[2] = {VMON_A, VMON_B};
struct VMon { bool wired = false, inDip = false; uint16_t minWin = 0xFFFF, dipMin = 0xFFFF; uint32_t dipStartMs = 0, dips = 0; };
VMon vmon[2];
uint8_t vmonNext = 0;
void serviceVmon() {
  int k = vmonNext; vmonNext ^= 1;                         // one pin per loop pass (~10 us each)
  if (VMON[k] < 0) return;
  uint16_t mv = (uint32_t)analogRead(VMON[k]) * 3300 / 4095;
  VMon& v = vmon[k];
  if (!v.wired) { if (mv < 2500) return; v.wired = true; }   // the pull-down keeps an unwired pin near 0 V
  if (mv < v.minWin) v.minWin = mv;
  uint32_t ms = millis();
  if (!v.inDip) {
    if (mv < 3300UL * VDIP_PCT / 100) { v.inDip = true; v.dipStartMs = ms; v.dipMin = mv; }
  } else {
    if (mv < v.dipMin) v.dipMin = mv;
    if (mv >= 3300UL * (VDIP_PCT + 3) / 100) {             // back (3 % hysteresis)
      v.inDip = false; v.dips++;
      say("@vdip bus=%s min_mv=%u ms=%lu n=%lu", k ? "B" : "A", (unsigned)v.dipMin, (unsigned long)(ms - v.dipStartMs), (unsigned long)v.dips);
    }
  }
}

// ---------------- status ----------------
uint8_t bootRec[2] = {0xFF, 0xFF}, bootClk[2] = {0, 0};   // power-up bus check: 0xFF = bus was idle, else busRecoverPins()
void printInfo() {
  char bb[40]; int bl = 0;                                 // boot_bus=A:-,B:6+ (- idle, N clocks then free +, stuck !)
  for (int k = 0; k < 2; k++) {
    if (bootRec[k] == 0xFF) bl += snprintf(bb + bl, sizeof bb - bl, "%s%c:-", k ? "," : "", 'A' + k);
    else bl += snprintf(bb + bl, sizeof bb - bl, "%s%c:%u%c", k ? "," : "", 'A' + k, bootClk[k], bootRec[k] == 0 ? '+' : '!');
  }
  char pl[220]; int L = 0; pl[0] = 0;
  for (int i = 0; i < NIMU; i++)
    L += snprintf(pl + L, sizeof pl - L, "%s%s:%s%d:%02X:%d", i ? "," : "", imus[i].name, imus[i].bus->name, imus[i].ch, imus[i].addr, imus[i].ok());
  char rst[8]; for (int i = 0; i < NIMU; i++) rst[i] = imus[i].hasRst() ? '1' : '0'; rst[NIMU] = 0;
  // srsr = why the Teensy last started (SRC_SRSR, read at power-up); resume=1: lost IMUs are first looked for without a reset
  // mag_us: interval of the rotation vector + magnetic field reports (0 = magnetometer comparison off, "#V")
  say("@info fw=%s ver=%s frame_us=%lu report_us=%lu extras_us=%lu npods=%d pods=%s sd=%d link_baud=%lu i2c=%lu extras=%d"
      " imu_rst=%s mux_rst=%d%d bus_pwr=%d%d auto_reset=%d boot_bus=%s fetch=1 srsr=%lX resume=%d mag_us=%lu diag=1", FW_NAME, FW_VERSION,
      (unsigned long)FRAME_US, (unsigned long)Bno085::reportUs, (unsigned long)Bno085::extrasUs, NIMU, pl, USE_SD ? 1 : 0, (unsigned long)LINK_BAUD, (unsigned long)busA.runHz,
      Bno085::extras ? 1 : 0, rst, MUX_RST[0] >= 0, MUX_RST[1] >= 0, BUS_PWR[0] >= 0, BUS_PWR[1] >= 0, autoReset ? 1 : 0, bb,
      (unsigned long)resetCause, Bno085::resumeFirst ? 1 : 0, (unsigned long)Bno085::magUs);
}

void printStat(uint32_t winUs) {
  char b[700]; int L = snprintf(b, sizeof b, "@stat frame=%lu rec=%d recframes=%lu", (unsigned long)frame, recording ? 1 : 0, (unsigned long)recFrames);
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
  if (Bno085::magUs) {                                     // magnetometer comparison: rotation vector rate, and per IMU
    L += snprintf(b + L, sizeof b - L, " mhz=");           // rotation vector accuracy (racc) / magnetometer accuracy (macc)
    for (int i = 0; i < NIMU; i++) L += snprintf(b + L, sizeof b - L, "%s%s:%.1f", i ? "," : "", imus[i].name, imus[i].rvWin * 1e6f / winUs);
    L += snprintf(b + L, sizeof b - L, " racc=");
    for (int i = 0; i < NIMU; i++) L += snprintf(b + L, sizeof b - L, "%u", imus[i].rvAcc & 3);
    L += snprintf(b + L, sizeof b - L, " macc=");
    for (int i = 0; i < NIMU; i++) L += snprintf(b + L, sizeof b - L, "%u", imus[i].magAcc & 3);
  }
  for (int i = 0; i < NIMU; i++) imus[i].rvWin = imus[i].magWin = 0;
  L += snprintf(b + L, sizeof b - L, " vmin=");                // lowest mux supply in this second, mV (2.7; - = no wire)
  for (int k = 0; k < 2; k++) {
    if (vmon[k].wired && vmon[k].minWin != 0xFFFF) L += snprintf(b + L, sizeof b - L, "%s%c:%u", k ? "," : "", 'A' + k, (unsigned)vmon[k].minWin);
    else L += snprintf(b + L, sizeof b - L, "%s%c:-", k ? "," : "", 'A' + k);
    vmon[k].minWin = 0xFFFF;
  }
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
    if (Bno085::magUs)
      say("#   %s magnetometer: rotation vector accuracy %u (estimate %.1f deg), field %.1f %.1f %.1f uT, calibration accuracy %u", m.name,
          m.rvAcc, m.rvErr / 4096.0f * 57.29578f, m.mag[0] / 16.0f, m.mag[1] / 16.0f, m.mag[2] / 16.0f, m.magAcc);
    say("#   %s lost while running: %lu I2C errors, %lu silent, %lu reset itself | came back without a reset (heading kept): %lu",
        m.name, (unsigned long)m.lostI2c, (unsigned long)m.lostSilent, (unsigned long)m.lostSelf, (unsigned long)m.keptCount);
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

// ---------------- resets ----------------
struct BusPower { uint8_t st = 0; uint32_t t = 0; uint32_t cycles = 0; };   // st: 0 on, 1 off, 2 settling
BusPower bpwr[2];
I2cBus* const BUSES[2] = {&busA, &busB};
int busIndex(const I2cBus* b) { return b == &busA ? 0 : 1; }
// automatic resets per bus (see AUTOMATIC at the top). Times in ms since none of the bus's IMUs ran.
struct AutoBus {
  uint32_t deadMs = 0, lastRecMs = 0, lastPwrMs = 0;
  uint8_t nRec = 0, nMux = 0, nPwr = 0;
  int8_t lastR = 0;                                        // result of the last bus recovery (0 free, 1 SDA stuck, 2 SCL stuck)
  bool muxOk = true, gaveUp = false;                       // the mux answered after the last bus recovery
};
AutoBus autoBus[2];
#ifndef AUTO_RECOVER_MS
#define AUTO_RECOVER_MS 2000         // first bus recovery
#endif
#ifndef AUTO_RECOVER_EVERY_MS
#define AUTO_RECOVER_EVERY_MS 5000   // ... and again this often
#endif
#ifndef AUTO_PWR_MS
#define AUTO_PWR_MS 60000            // no power cycle before this
#endif
#ifndef AUTO_PWR_HOLD_MS
#define AUTO_PWR_HOLD_MS 300000      // ... and not before this while an un-reset IMU may still have its heading
#endif
const uint32_t AUTO_MUX_MS[] = {5000, 20000, 60000};       // mux resets, only while the mux does not answer
const uint8_t AUTO_PWR_MAX = 3;                            // power cycles: 2 min after the 1st, 4 min after the 2nd

void resetSay(const char* what, const char* target, const char* event, const char* by, const char* why = nullptr) {
  if (why) say("@reset what=%s target=%s event=%s by=%s why=%s", what, target, event, by, why);
  else say("@reset what=%s target=%s event=%s by=%s", what, target, event, by);
}

// ---- I2C bus recovery (SCL clocking) ----
// A device stopped in the middle of a byte keeps SDA low until it has seen the rest of that byte and its ACK slot:
// at most 8 bits + 1, so up to 9 SCL clocks free it whatever bit it stopped on. Lines are driven open-drain only
// (low, or released to the boards' pull-ups) - never pushed high, which would fight a device holding the line.
// Then a START + STOP with SCL high puts every device back to idle, and the I2C port is set up again.
// Blocking ~100 us at a 100 kHz pace. Returns: 0 bus free (it was or now is), 1 SDA still low after 9 clocks,
// 2 SCL held low by a device (clock stretching that never ends: recovery cannot help, reset or power-cycle).
// Clear the output latch through the GPIO clear register first: on Teensy 4, digitalWrite(LOW) on an INPUT pin only
// changes its pull resistor, and Wire's own force_clock() leaves the latch HIGH - the pin would then drive HIGH push-pull.
static inline void odLow(uint8_t pin) { *portClearRegister(pin) = digitalPinToBitMask(pin); pinMode(pin, OUTPUT); }
static inline void odRelease(uint8_t pin) { pinMode(pin, INPUT_PULLUP); }   // + the boards' 10 k pull-ups
uint8_t lastClocks[2] = {0, 0};
int busRecoverPins(uint8_t sda, uint8_t scl, uint8_t& clocks) {
  odRelease(sda); odRelease(scl);
  delayMicroseconds(10);
  clocks = 0;
  uint32_t t0 = micros();
  while (digitalRead(scl) == LOW) {                        // a device may still be stretching the clock: wait a bit
    if (micros() - t0 > 2000) return 2;
  }
  for (int i = 0; i < 9 && digitalRead(sda) == LOW; i++) {
    odLow(scl); delayMicroseconds(5);
    odRelease(scl); delayMicroseconds(5);
    uint32_t t1 = micros();
    while (digitalRead(scl) == LOW && micros() - t1 < 1000) {}   // allow stretching on each clock
    clocks++;
  }
  if (digitalRead(sda) == LOW) return 1;                  // still held after 9 clocks
  // SCL is high and SDA is free here. SDA free can also mean the chip is sending a '1' in the middle of a byte: taking
  // SCL low for a normal STOP would let it shift out its next bit (maybe a 0) over our STOP. So, without touching SCL:
  // SDA low = START (resets every chip's I2C state machine at once), SDA high = STOP.
  odLow(sda); delayMicroseconds(5);
  odRelease(sda); delayMicroseconds(5);
  return digitalRead(sda) == HIGH && digitalRead(scl) == HIGH ? 0 : 1;
}

// recover bus k: stop using it, clock it free, set the port up again, start the IMUs that were not running
int busRecover(int k, const char* by, bool quiet = false) {
  I2cBus* b = BUSES[k];
  if (bpwr[k].st) return 0;                                // being power-cycled
  b->w->end();
  int r = busRecoverPins(BUS_SDA[k], BUS_SCL[k], lastClocks[k]);
  b->w->begin(); b->w->begin();                           // 2nd: reset the port again now its pins are connected
  b->hz = 0; b->speed(b->bootHz);
  b->mux.invalidate();
  uint32_t now = micros();
  // (a repeated automatic recovery that found the bus free leaves the IMUs' own retries alone)
  if (!quiet || r || lastClocks[k]) for (int i = 0; i < NIMU; i++) if (imus[i].bus == b && !imus[i].ok()) imus[i].restart(now, true);
  if (!quiet || r || lastClocks[k]) {
    char why[40]; snprintf(why, sizeof why, "clocks:%u,%s", lastClocks[k], r == 0 ? "sda-free" : r == 1 ? "sda-stuck" : "scl-stuck");
    resetSay("bus", b->name, r == 0 ? "recovered" : "stuck", by, why);
  }
  return r;
}

// TEST ONLY (#J): leave one chip stuck mid-byte, the way a Teensy reset in the middle of a read does, so the bus
// recovery can be tried on real hardware. Bit-banged: START, address + read, ACK, then data bits until the chip drives
// a 0 - and the clock simply stops there. The chip keeps SDA low until it is clocked out (#R, auto, or boot).
// target 0..5 = that IMU (through its mux channel), 'a'/'b' = the mux itself. Reply "@jam ... sda=0" = stuck.
void jamBus(char arg) {
  int k; uint8_t addr; const char* who;
  if (arg >= '0' && arg < '0' + NIMU) { Bno085& m = imus[arg - '0']; k = m.bus == &busA ? 0 : 1; addr = m.addr ? m.addr : 0x4A; who = m.name;
    if (!m.bus->mux.select(m.ch)) { say("@jam target=%s event=failed why=mux", who); return; } }
  else if (busArg(arg) >= 0) { k = busArg(arg); addr = BUSES[k]->mux.addr; who = k ? "muxB" : "muxA"; }
  else { say("@jam target=%c event=failed why=unknown", arg); return; }
  uint8_t sda = BUS_SDA[k], scl = BUS_SCL[k];
  auto sclHigh = [&]() { odRelease(scl); uint32_t t = micros(); while (digitalRead(scl) == LOW && micros() - t < 2000) {} };
  odRelease(sda); odRelease(scl); delayMicroseconds(10);
  odLow(sda); delayMicroseconds(5); odLow(scl); delayMicroseconds(5);            // START
  uint8_t a = (addr << 1) | 1;
  for (int i = 7; i >= 0; i--) {                                                  // address + R
    if (a >> i & 1) odRelease(sda); else odLow(sda);
    delayMicroseconds(5); sclHigh(); delayMicroseconds(5); odLow(scl);
  }
  odRelease(sda); delayMicroseconds(5); sclHigh(); delayMicroseconds(2);
  bool ack = digitalRead(sda) == LOW; delayMicroseconds(3); odLow(scl);            // ACK
  int bits = 0; bool held = false;
  for (int n = 0; n < 64 && ack; n++) {                                           // data bits (ACK each byte) until a 0
    delayMicroseconds(5); sclHigh(); delayMicroseconds(2);
    if (n % 9 == 8) { delayMicroseconds(3); odLow(scl); delayMicroseconds(2); odRelease(sda); continue; }   // our ACK slot (driven below)
    bits++;
    if (digitalRead(sda) == LOW) { held = true; break; }                        // chip drives 0: stop the clock here (SCL stays high)
    delayMicroseconds(3); odLow(scl);
    if (n % 9 == 7) odLow(sda);                                                    // master ACK for the next byte
  }
  delayMicroseconds(20);
  int level = digitalRead(sda);
  // The pins stay parked as GPIO inputs (not handed back to the I2C port), as after a Teensy reset: Teensy's own
  // Wire force_clock() could otherwise free the bus first, and the test would not show what busRecover() does.
  BUSES[k]->mux.invalidate();
  say("@jam target=%s bus=%s addr=%02X ack=%d bits=%d held=%d sda=%d", who, BUSES[k]->name, addr, ack, bits, held, level);
}

void imuReset(int i, const char* by) {
  imus[i].restartHard(micros());
  resetSay("imu", imus[i].name, imus[i].hasRst() ? "pulse" : "soft", by);
}

bool muxReset(int k, const char* by) {
  if (MUX_RST[k] < 0) { resetSay("mux", BUSES[k]->name, "refused", by, "nowire"); return false; }
  BUSES[k]->mux.hardReset();                               // all channels off; running IMUs carry on (verify re-selects)
  uint32_t now = micros();
  for (int i = 0; i < NIMU; i++) if (imus[i].bus == BUSES[k] && !imus[i].ok()) imus[i].restart(now, true);
  resetSay("mux", BUSES[k]->name, "pulse", by);
  return true;
}

// power off: nothing may feed the unpowered boards through a pin, so SDA / SCL and the RST wires are driven low
bool powerCycle(int k, const char* by) {
  if (BUS_PWR[k] < 0) { resetSay("pwr", BUSES[k]->name, "refused", by, "nowire"); return false; }
  if (bpwr[k].st) return true;
  I2cBus* b = BUSES[k];
  for (int i = 0; i < NIMU; i++) if (imus[i].bus == b) { imus[i].halt("reset"); imus[i].rstLevel(false); }
  b->w->end();
  for (uint8_t pin : {BUS_SDA[k], BUS_SCL[k]}) odLow(pin);
  if (MUX_RST[k] >= 0) digitalWrite(MUX_RST[k], LOW);
  digitalWrite(BUS_PWR[k], !BUS_PWR_ON);
  bpwr[k].st = 1; bpwr[k].t = millis(); bpwr[k].cycles++;
  resetSay("pwr", b->name, "off", by);
  return true;
}

void servicePower() {
  for (int k = 0; k < 2; k++) {
    BusPower& p = bpwr[k];
    if (p.st == 1 && millis() - p.t >= BUS_OFF_MS) {       // power back on, chips still held in reset
      digitalWrite(BUS_PWR[k], BUS_PWR_ON);
      p.st = 2; p.t = millis();
    } else if (p.st == 2 && millis() - p.t >= 20) {        // rail up: I2C back, resets released, IMUs started
      I2cBus* b = BUSES[k];
      b->w->begin(); b->hz = 0; b->speed(b->bootHz);
      b->mux.begin();                                      // RST pad high again
      uint32_t now = micros(); int j = 0;
      for (int i = 0; i < NIMU; i++) if (imus[i].bus == b) { imus[i].rstLevel(true); imus[i].begin(now, 300000 + 20000 * j++, false); }
      p.st = 0;
      char n[12]; snprintf(n, sizeof n, "%lu", (unsigned long)p.cycles);
      resetSay("pwr", b->name, "on", "-", n);
    }
  }
}

// once a second: a bus with none of its IMUs running. Gentlest step first; a part is reset only when it is the part
// that shows the fault, and a power cycle (every IMU on the bus loses its heading) only when nothing else is left.
void serviceAutoReset() {
  for (int k = 0; k < 2; k++) {
    AutoBus& a = autoBus[k];
    bool any = false, holding = false;
    for (int i = 0; i < NIMU; i++) if (imus[i].bus == BUSES[k]) { if (imus[i].ok()) any = true; if (imus[i].holding()) holding = true; }
    if (any) { a = AutoBus(); continue; }
    if (bpwr[k].st) continue;
    uint32_t ms = millis();
    if (!a.deadMs) { a.deadMs = ms ? ms : 1; continue; }
    if (!autoReset || ms - bootMs < 3000 || dumping) continue;
    uint32_t dead = ms - a.deadMs;
    // 1. bus recovery: frees a stuck SDA and sets the I2C port up again. It resets no chip, so it also runs while
    //    recording, and again every few seconds (said once, and again only when it had something to free)
    if (dead >= AUTO_RECOVER_MS && (!a.nRec || ms - a.lastRecMs >= AUTO_RECOVER_EVERY_MS)) {
      a.lastR = busRecover(k, "auto", a.nRec > 0);
      a.muxOk = a.lastR == 0 && BUSES[k]->mux.present();
      if (a.nRec < 255) a.nRec++;
      a.lastRecMs = ms;
      continue;
    }
    if (!a.nRec || (recording && !AUTO_RESET_REC)) continue;
    // 2. mux reset: only when the bus is free and the mux still does not answer (a mux that answers is not the fault)
    if (a.lastR == 0 && !a.muxOk && a.nMux < sizeof AUTO_MUX_MS / sizeof AUTO_MUX_MS[0] && dead >= AUTO_MUX_MS[a.nMux]) {
      a.nMux++;
      if (MUX_RST[k] >= 0) muxReset(k, "auto");
      continue;
    }
    // 3. power cycle: the bus is still stuck low after the recoveries, or no IMU on it has a heading left to lose
    //    (each was reset already and still does not start). While un-reset IMUs wait (open contact: they run on behind
    //    it, and a power cycle cannot close a contact) only after AUTO_PWR_HOLD_MS.
    if (a.gaveUp || BUS_PWR[k] < 0 || dead < AUTO_PWR_MS) continue;
    if (a.lastR == 0 && holding && dead < AUTO_PWR_HOLD_MS) continue;
    if (a.nPwr >= AUTO_PWR_MAX) {
      a.gaveUp = true;
      say("# bus %s: no IMU came back after %u automatic power cycles; leaving it alone (#P%c to try again)",
          BUSES[k]->name, (unsigned)AUTO_PWR_MAX, k ? 'b' : 'a');
      continue;
    }
    if (a.nPwr && ms - a.lastPwrMs < (uint32_t)AUTO_PWR_MS * (1UL << a.nPwr)) continue;
    a.nPwr++; a.lastPwrMs = ms;
    powerCycle(k, "auto");
  }
}

void rebootTeensy(const char* by) {
  if (recording) endRec();
  resetSay("teensy", "-", "reboot", by);
  Serial2.flush(); Serial.flush(); delay(30);
  SCB_AIRCR = 0x05FA0004;                                  // system reset request
  while (1) {}
}

int busArg(char a) { return a == 'a' || a == 'A' || a == '0' ? 0 : a == 'b' || a == 'B' || a == '1' ? 1 : -1; }

void resetCmd(char kind, char arg, bool force) {
  bool busy = recording || startPending || dumping;
  if (kind == '?') { printInfo(); return; }
  if (kind == 'R' && busArg(arg) >= 0 && !recording) { busRecover(busArg(arg), "user"); return; }
  if (kind == 'J') { if (busy) say("@jam target=%c event=refused why=recording", arg); else jamBus(arg); return; }
  if (kind == 'A') { autoReset = arg == '1'; if (autoReset) for (int k = 0; k < 2; k++) autoBus[k] = AutoBus();
                     say("@reset what=auto target=- event=%s by=user", autoReset ? "on" : "off"); return; }
  char tgt[4] = {arg, 0};
  if (busy && !force) { resetSay(kind == 'L' ? "imu" : kind == 'M' ? "mux" : kind == 'P' ? "pwr" : kind == 'R' ? "bus" : kind == 'S' ? "i2c" : kind == 'V' ? "mag" : "teensy", tgt, "refused", "user",
                                 recording || startPending ? "recording" : "dumping"); return; }
  switch (kind) {
    case 'L':
      if (arg == 'a') { for (int i = 0; i < NIMU; i++) imuReset(i, "user"); return; }
      if (arg >= '0' && arg < '0' + NIMU) { imuReset(arg - '0', "user"); return; }
      break;
    case 'M': if (busArg(arg) >= 0) { muxReset(busArg(arg), "user"); return; } break;
    case 'P': if (busArg(arg) >= 0) { autoBus[busArg(arg)] = AutoBus(); powerCycle(busArg(arg), "user"); return; } break;
    case 'R': if (busArg(arg) >= 0) { busRecover(busArg(arg), "user"); return; } break;
    case 'T': rebootTeensy("user"); return;
    case 'V':                                              // magnetometer comparison: rotation vector + field, 0 = off
      if (arg == '0' || arg == '1' || arg == '5' || arg == '9') {
        if (recording || startPending) { resetSay("mag", tgt, "refused", "user", "recording"); return; }   // also with '!': the
                                                           // SD file's columns cannot change in the middle of a recording
        Bno085::magUs = arg == '0' ? 0 : arg == '1' ? 100000 : arg == '5' ? 20000 : 10000;
        for (int i = 0; i < NIMU; i++) { imus[i].reconfigure(); imus[i].rvNew = imus[i].magNew = false; imus[i].rvAcc = imus[i].magAcc = 0; }
#if USE_SD
        if (armed && !trialOpen) { sdFile.close(); sd.remove(trialName); armTrial(); }   // the next file gets the new columns
#endif
        say("@mag us=%lu", (unsigned long)Bno085::magUs);
        printInfo(); printHeader();
        return;
      }
      break;
    case 'S':                                              // streaming I2C clock, both buses (applied at the next transfer)
      if (arg == '1' || arg == '2' || arg == '4') {
        for (I2cBus* b : BUSES) b->runHz = (uint32_t)(arg - '0') * 100000UL;
        snprintf(tgt, sizeof tgt, "%c00", arg);
        resetSay("i2c", tgt, "set", "user");
        printInfo();
        return;
      }
      break;
  }
  resetSay("?", tgt, "refused", "user", "unknown");
}

// #Fnnn: send TRIALnnn.CSV (any closed recording, not only the last one)
void fetchTrial(int n, bool usb) {
#if USE_SD
  char nm[16]; snprintf(nm, sizeof nm, "TRIAL%03d.CSV", n);
  if (dumping) { say("@dump busy file=%s", dumpName); return; }
  if (!sdOk) { say("@dump none reason=no-sd file=%s", nm); return; }
  if (n < 1 || !sd.exists(nm)) { say("@dump none reason=no-such-file file=%s", nm); return; }
  dumpStart(nm, usb);
#else
  say("@dump none reason=no-sd file=-");
#endif
}

// '#' commands: "#L3", "#Pa", "#!Pa" (forced), "#T", "#F007"; one parser per source so USB and WiFi bytes never mix
struct ResetParse { uint8_t st = 0; char kind = 0; bool force = false; uint8_t nd = 0; int num = 0; };
ResetParse rparse[2];
bool resetParse(char c, bool fromUsb) {
  ResetParse& r = rparse[fromUsb ? 1 : 0];
  if (!r.st) { if (c != '#') return false; r.st = 1; r.force = false; return true; }
  if (r.st == 1) {
    if (c == '!') { r.force = true; return true; }
    if (c == 'T' || c == '?') { r.st = 0; resetCmd(c, 0, r.force); return true; }
    if (c == 'L' || c == 'M' || c == 'P' || c == 'A' || c == 'R' || c == 'J' || c == 'S' || c == 'V') { r.kind = c; r.st = 2; return true; }
    if (c == 'F') { r.st = 3; r.nd = 0; r.num = 0; return true; }
    r.st = 0; return true;
  }
  if (r.st == 3) {                                         // #F + exactly 3 digits
    if (c < '0' || c > '9') { r.st = 0; say("@dump none reason=bad-name file=-"); return true; }
    r.num = r.num * 10 + (c - '0');
    if (++r.nd == 3) { r.st = 0; fetchTrial(r.num, fromUsb && usbBinary); }
    return true;
  }
  r.st = 0; resetCmd(r.kind, c, r.force);
  return true;
}

void handleCmd(char c, bool fromUsb) {
  if (resetParse(c, fromUsb)) return;
  switch (c) {
    case 'a': case 'A':
      if (recording || startPending) { say("# extras: not while recording"); break; }
      Bno085::extras = c == 'a';
      for (int i = 0; i < NIMU; i++) imus[i].reconfigure();
#if USE_SD
      if (armed && !trialOpen) { sdFile.close(); sd.remove(trialName); armTrial(); }   // the next file gets the new columns
#endif
      say("@extras %s", Bno085::extras ? "on" : "off");
      printInfo(); printHeader();
      break;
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
  for (int k = 0; k < 2; k++) if (BUS_PWR[k] >= 0) { digitalWrite(BUS_PWR[k], BUS_PWR_ON); pinMode(BUS_PWR[k], OUTPUT); digitalWrite(BUS_PWR[k], BUS_PWR_ON); }
  // boot: a device left mid-byte by a Teensy reset may hold SDA low - clock it free before the I2C ports start
  for (int k = 0; k < 2; k++) {
    pinMode(BUS_SDA[k], INPUT_PULLUP); pinMode(BUS_SCL[k], INPUT_PULLUP); delayMicroseconds(20);
    if (digitalRead(BUS_SDA[k]) == LOW || digitalRead(BUS_SCL[k]) == LOW) bootRec[k] = busRecoverPins(BUS_SDA[k], BUS_SCL[k], bootClk[k]);
  }
  for (I2cBus* b : {&busA, &busB}) {
    b->w->begin();
    b->speed(b->bootHz);
    b->mux.w = b->w;
    b->mux.rstPin = MUX_RST[b == &busA ? 0 : 1];
    b->mux.begin();
  }
  Bno085::reportUs = REPORT_US;
  Bno085::extrasUs = EXTRAS_US;
  Bno085::onState = podLine;
  Bno085::onCause = causeLine;
  analogReadResolution(12); analogReadAveraging(1);         // supply monitor: fast single reads
  for (int k = 0; k < 2; k++) if (VMON[k] >= 0) pinMode(VMON[k], INPUT_PULLDOWN);
  for (int k = 0; k < 2; k++) if (bootRec[k] != 0xFF) {
    char why[40]; snprintf(why, sizeof why, "clocks:%u,%s", bootClk[k], bootRec[k] == 0 ? "sda-free" : bootRec[k] == 1 ? "sda-stuck" : "scl-stuck");
    resetSay("bus", BUSES[k]->name, bootRec[k] == 0 ? "recovered" : "stuck", "boot", why);
  }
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
  uint8_t accBits = 0, gyrBits = 0;
  if (Bno085::extras) {
    for (int i = 0; i < NIMU; i++) { if (imus[i].accNew && imus[i].ok()) accBits |= 1 << i; if (imus[i].gyrNew && imus[i].ok()) gyrBits |= 1 << i; }
    sendExtras(frame, accBits, gyrBits);                   // before its frame, so the PC has both when the frame arrives
  }
  uint8_t rvBits = 0, magBits = 0;
  if (Bno085::magUs) {
    for (int i = 0; i < NIMU; i++) { if (imus[i].rvNew && imus[i].ok()) rvBits |= 1 << i; if (imus[i].magNew && imus[i].ok()) magBits |= 1 << i; }
    if (rvBits | magBits) sendMag(frame, rvBits, magBits);
  }
  sendFrame(frame, tFrame, freshBits);
  bool text = verbose && !usbBinary;
#if USE_SD
  bool toSd = recording && trialOpen;
#else
  bool toSd = false;
#endif
  if (text || toSd) {
    static char line[2200];                                // extras + magnetometer: ~1400 characters
    int L = snprintf(line, sizeof line, "F,%lu,%lu", (unsigned long)frame, (unsigned long)tFrame);
    for (int i = 0; i < NIMU; i++) {
      Bno085& m = imus[i];
      L += snprintf(line + L, sizeof line - L, ",%d,%d,%.5f,%.5f,%.5f,%.5f", m.ok(), (freshBits >> i) & 1, m.q[0], m.q[1], m.q[2], m.q[3]);
    }
    for (int i = 0; i < NIMU; i++)
      L += snprintf(line + L, sizeof line - L, ",%ld", imus[i].ok() ? (long)(int32_t)(tFrame - imus[i].lastRepUs) : 0L);
    if (Bno085::extras)
      for (int i = 0; i < NIMU; i++) {
        const int16_t* a = imus[i].acc; const int16_t* g = imus[i].gyr;
        L += snprintf(line + L, sizeof line - L, ",%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%d,%d", a[0] / 256.0f, a[1] / 256.0f, a[2] / 256.0f,
                      g[0] / 512.0f, g[1] / 512.0f, g[2] / 512.0f, (accBits >> i) & 1, (gyrBits >> i) & 1);
      }
    if (Bno085::magUs)
      for (int i = 0; i < NIMU; i++) {
        Bno085& m = imus[i];
        L += snprintf(line + L, sizeof line - L, ",%.5f,%.5f,%.5f,%.5f,%.4f,%.2f,%.2f,%.2f,%u,%u,%d,%d", m.qm[0] / 16384.0f, m.qm[1] / 16384.0f,
                      m.qm[2] / 16384.0f, m.qm[3] / 16384.0f, m.rvErr / 4096.0f, m.mag[0] / 16.0f, m.mag[1] / 16.0f, m.mag[2] / 16.0f,
                      m.rvAcc & 3, m.magAcc & 3, (rvBits >> i) & 1, (magBits >> i) & 1);
      }
    line[L++] = '\n';
    if (text) Serial.write(line, L);
#if USE_SD
    if (toSd) { sdWrite(line, L); trialFrames++; }
#endif
  }
  for (int i = 0; i < NIMU; i++) imus[i].fresh = imus[i].accNew = imus[i].gyrNew = imus[i].rvNew = imus[i].magNew = false;
  if (recording) recFrames++;
  frame++;
  digitalWrite(LED_PIN, recording ? (frame / 12) & 1 : (frame / 50) & 1);   // fast blink = recording
}

// one IMU step on this bus (round robin over the IMUs whose step is due)
void serviceBus(I2cBus& b) {
  if (bpwr[busIndex(&b)].st) return;                       // being power-cycled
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
  serviceVmon();
  uint32_t now = micros();
  servicePower();
  if (now - statUs >= 1000000) { printStat(now - statUs); statUs = now; serviceAutoReset(); }
  while (Serial2.available()) linkRx(Serial2.read());
  while (Serial.available()) handleCmd(Serial.read(), true);
  if (usbBinary && !Serial.dtr()) usbBinary = false;
  uint32_t lu = micros() - loopStartUs; if (lu > maxLoopUs) maxLoopUs = lu;
}
