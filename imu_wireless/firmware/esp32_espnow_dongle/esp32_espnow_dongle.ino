// =====================================================================
//  USB dongle for the wireless IMU logger - Seeed XIAO ESP32-C3, plugged into the PC.
//  Body module (XIAO ESP32-S3, esp32_wifi_bridge 1.2+)  ~ ESP-NOW ~  this dongle  == USB serial ==  PC (IMU Wireless GUI).
//  The PC's own WiFi is not used, so it can stay on the internet.
//
//  WIRING: none. Only the USB-C cable to the PC. Use the XIAO's antenna (U.FL), and a short USB extension cable if
//  the PC's case or a USB 3 socket next to the dongle disturbs 2.4 GHz.
//
//  WHAT IT DOES (espnow_link.h = the protocol, espnow_radio.h = the radio; the same two files as in esp32_wifi_bridge)
//   - Looks through WiFi channels 1-13 (250 ms each) for a bridge saying hello (the hello names the bridge's channel),
//     connects, and stays on that channel.
//     Pairing "any" (default): the first bridge heard that has no dongle. Paired to one bridge (its address, kept in
//     flash): only that one, and it is taken over even when another dongle has it.
//   - Radio -> USB: frames ('F', 'X') as they come, numbered by the bridge so lost ones are counted here; everything
//     else arrives in order and complete (repeated by the bridge until acknowledged). Only whole packets go to the PC.
//   - USB -> radio: the PC's packets ('C' commands for the Teensy, 'Z' for the bridge), repeated until acknowledged.
//     'Y' packets are for the dongle itself:
//       "pair any" | "pair AABBCCDDEEFF" (the address in an @seen line) | "rate 0".."rate 6" (espnow_radio.h)
//       "status" | "restart"
//   - Every second, as 'B' packets (the PC protocol's status type):
//       @dongle name= ver= mac= link=0/1 peer= peer_mac= ch= rssi= rate= pair=any/<mac> rx_s= lost= late= rx_r= dup=
//               tx_r= retx= fail= usb_drop= rx_over= links= up_s=
//         lost = stream (frame) radio packets that never arrived, counted from the bridge's numbering
//         retx / fail = the dongle's own packets repeated / not acknowledged by the bridge's radio
//         usb_drop = packets not passed on because the PC was not reading the USB port
//       @seen name= mac= rssi= ch= linked= age_ms=      one line per bridge heard in the last 5 s
//
//  USB: the ESP32-C3's built-in USB serial (CDC). The baud rate set on the PC does not matter.
//  BOARD: XIAO_ESP32C3 (esp32 by Espressif 3.x), USB CDC On Boot "Enabled" (the default for this board).
//  (arduino-cli: --fqbn esp32:esp32:XIAO_ESP32C3)
// =====================================================================
#include <WiFi.h>
#include <Preferences.h>
#include "espnow_radio.h"

#if !ARDUINO_USB_CDC_ON_BOOT
#error "Set Tools > USB CDC On Boot to Enabled: the dongle talks to the PC over the chip's own USB port"
#endif

#define DONGLE_VERSION "1.0"
const uint16_t MAX_PAYLOAD = 1024;                   // as in esp32_wifi_bridge.ino
const uint32_t DWELL_MS = 250;                       // per channel while looking for a bridge

enl::Link radio;
static uint8_t streamMem[256];                       // the dongle sends no frames
static uint8_t relMem[4096];                         // the PC's commands waiting for the radio
Preferences prefs;
char name[24];
uint8_t myMac[6];
uint8_t channel = 1;
uint32_t usbDrops = 0, badFromPc = 0, hopMs = 0;

// (the structs stay above the first function: Arduino puts its function prototypes there)
struct Parser { uint8_t st = 0; uint16_t len = 0, got = 0; uint8_t pkt[6 + MAX_PAYLOAD]; uint16_t n = 0; };
Parser fromBridge, fromPc;
struct Seen { uint8_t mac[6]; char name[24]; int8_t rssi; uint8_t ch; bool linked; uint32_t ms; bool used; };
Seen seen[6];
void setChannel(uint8_t ch) { channel = ch; esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE); }

// ---------------- to the PC ----------------
static uint8_t out[16384]; static size_t outN = 0;
const size_t OUT_KEEP = 4096;                        // kept free for text / SD chunks: frames are dropped first

bool queueOut(const uint8_t* p, size_t n, bool live) {
  if (outN + n > sizeof out - (live ? OUT_KEEP : 0)) { usbDrops++; return false; }
  memcpy(out + outN, p, n); outN += n;
  return true;
}
void flushUsb() {
  if (!outN) return;
  int room = Serial.availableForWrite();
  if (room <= 0) return;
  size_t w = Serial.write(out, outN < (size_t)room ? outN : (size_t)room);
  if (w < outN) memmove(out, out + w, outN - w);
  outN -= w;
}
void sendPkt(uint8_t type, const char* text) {       // the dongle's own packet
  uint16_t n = strlen(text); if (n > MAX_PAYLOAD) n = MAX_PAYLOAD;
  static uint8_t b[6 + MAX_PAYLOAD]; b[0] = 0xA5; b[1] = type; b[2] = n; b[3] = n >> 8; memcpy(b + 4, text, n);
  uint8_t s1 = 0, s2 = 0; for (int i = 1; i < 4 + n; i++) { s1 += b[i]; s2 += s1; }
  b[4 + n] = s1; b[5 + n] = s2;
  queueOut(b, n + 6, false);
}

// frames: whole packets already
void radioStream(const uint8_t* p, int n) { queueOut(p, n, true); }

// the reliable byte stream: pass on whole, checked packets only (a frame may go to the PC between two of them)
bool feed(Parser& P, uint8_t c, uint16_t maxLen) {  // true: P.pkt holds a whole packet of P.n bytes with a good checksum
  switch (P.st) {
    case 0: if (c == 0xA5) { P.n = 0; P.pkt[P.n++] = c; P.st = 1; } return false;
    case 1: P.pkt[P.n++] = c; P.st = 2; return false;
    case 2: P.pkt[P.n++] = c; P.len = c; P.st = 3; return false;
    case 3: P.pkt[P.n++] = c; P.len |= c << 8; P.got = 0;
            if (P.len > maxLen) P.st = 0; else P.st = P.len ? 4 : 5; return false;
    case 4: P.pkt[P.n++] = c; if (++P.got == P.len) P.st = 5; return false;
    case 5: P.pkt[P.n++] = c; P.st = 6; return false;
    default: {
      P.pkt[P.n++] = c; P.st = 0;
      uint8_t s1 = 0, s2 = 0;
      for (int i = 1; i < 4 + P.len; i++) { s1 += P.pkt[i]; s2 += s1; }
      return s1 == P.pkt[P.n - 2] && s2 == P.pkt[P.n - 1];
    }
  }
}
void radioBytes(const uint8_t* p, int n) {
  for (int i = 0; i < n; i++) if (feed(fromBridge, p[i], MAX_PAYLOAD)) queueOut(fromBridge.pkt, fromBridge.n, false);
}

// ---------------- bridges heard ----------------
void heard(const uint8_t* mac, const char* nm, bool linked, uint16_t ch) {
  // heard one channel off (802.11b signals overlap): go to the bridge's own channel
  if (ch >= 1 && ch <= 13 && ch != channel && !radio.linked && !radio.connecting) setChannel(ch);
  Seen* s = nullptr;
  for (auto& e : seen) if (e.used && !memcmp(e.mac, mac, 6)) s = &e;
  if (!s) for (auto& e : seen) if (!e.used || millis() - e.ms > 5000) { s = &e; break; }
  if (!s) return;
  memcpy(s->mac, mac, 6); strncpy(s->name, nm, sizeof s->name - 1); s->name[sizeof s->name - 1] = 0;
  s->rssi = enr::rssiNow; s->ch = ch >= 1 && ch <= 13 ? ch : channel; s->linked = linked; s->ms = millis(); s->used = true;
}
const char* peerName() {
  for (auto& e : seen) if (e.used && !memcmp(e.mac, radio.peer, 6)) return e.name;
  return "-";
}

// ---------------- status ----------------
void sendStatus() {
  char b[520], mm[13], pm[13] = "-", pr[13] = "any";
  enr::macText(myMac, mm);
  if (radio.linked) enr::macText(radio.peer, pm);
  if (!radio.pairAny) enr::macText(radio.pairMac, pr);
  snprintf(b, sizeof b, "@dongle name=%s ver=%s mac=%s link=%d peer=%s peer_mac=%s ch=%u rssi=%d rate=%u pair=%s rx_s=%lu lost=%lu late=%lu"
           " rx_r=%lu dup=%lu tx_r=%lu retx=%lu fail=%lu usb_drop=%lu rx_over=%lu links=%lu up_s=%lu",
           name, DONGLE_VERSION, mm, radio.linked ? 1 : 0, radio.linked ? peerName() : "-", pm, channel, radio.linked ? enr::rssiPeer : 0,
           radio.rate, pr, (unsigned long)radio.st.rxStream, (unsigned long)radio.st.streamLost, (unsigned long)radio.st.streamLate,
           (unsigned long)radio.st.rxRel, (unsigned long)radio.st.rxDup, (unsigned long)radio.st.txRel, (unsigned long)radio.st.retx,
           (unsigned long)radio.st.txFail, (unsigned long)usbDrops, (unsigned long)enr::rxOverrun, (unsigned long)radio.st.links,
           (unsigned long)(millis() / 1000));
  sendPkt('B', b);
  for (auto& e : seen) {
    if (!e.used || millis() - e.ms > 5000) continue;
    char m[13]; enr::macText(e.mac, m);
    snprintf(b, sizeof b, "@seen name=%s mac=%s rssi=%d ch=%u linked=%d age_ms=%lu", e.name, m, e.rssi, e.ch, e.linked ? 1 : 0,
             (unsigned long)(millis() - e.ms));
    sendPkt('B', b);
  }
}

// ---------------- the PC's 'Y' commands ----------------
bool restartPending = false; uint32_t restartAt = 0;
bool hexMac(const char* t, uint8_t* m) {
  for (int i = 0; i < 12; i++) if (!isxdigit((unsigned char)t[i])) return false;
  for (int i = 0; i < 6; i++) { char h[3] = {t[2 * i], t[2 * i + 1], 0}; m[i] = strtoul(h, nullptr, 16); }
  return true;
}
void dongleCmd(const char* c, uint16_t n) {
  char t[40]; if (n >= sizeof t) n = sizeof t - 1; memcpy(t, c, n); t[n] = 0;
  if (!strcmp(t, "restart")) { sendPkt('B', "@dongle restarting"); restartPending = true; restartAt = millis() + 200; return; }
  if (!strcmp(t, "pair any")) {
    radio.pairAny = true; prefs.putBool("any", true); radio.drop();
  } else if (!strncmp(t, "pair ", 5) && strlen(t + 5) == 12 && hexMac(t + 5, radio.pairMac)) {
    radio.pairAny = false; prefs.putBool("any", false); prefs.putBytes("mac", radio.pairMac, 6); radio.drop();
  } else if (!strncmp(t, "rate ", 5) && t[5] >= '0' && t[5] < '0' + enr::NRATES && !t[6]) {
    radio.rate = t[5] - '0'; prefs.putUChar("rate", radio.rate); radio.drop();      // the new rate goes out with the connect
  }
  sendStatus();                                      // "status" and unknown commands: just the status
}
void fromUsb() {
  uint8_t b[128]; int m;
  while ((m = Serial.available()) > 0) {
    m = Serial.read(b, m < (int)sizeof b ? m : sizeof b); if (m <= 0) break;
    for (int i = 0; i < m; i++) {
      if (!feed(fromPc, b[i], 64)) continue;         // the PC's packets are short ('C', 'Z', 'Y')
      if (fromPc.pkt[1] == 'Y') dongleCmd((const char*)fromPc.pkt + 4, fromPc.len);
      else if (!radio.sendReliable(fromPc.pkt, fromPc.n)) badFromPc++;   // no bridge linked (or 4 KB of commands waiting)
    }
  }
}

void setup() {
  Serial.setTxBufferSize(4096);
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);                          // never wait for a PC that is not reading
  WiFi.persistent(false);
  WiFi.mode(WIFI_STA);                               // radio on, joined to nothing
  WiFi.setSleep(false);                              // receiver always on
  esp_wifi_get_mac(WIFI_IF_STA, myMac);
  snprintf(name, sizeof name, "IMU-DONGLE-%02X%02X", myMac[4], myMac[5]);
  prefs.begin("dongle", false);
  radio.dongle = true;
  strncpy(radio.name, name, sizeof radio.name - 1);
  radio.pairAny = prefs.getBool("any", true);
  if (!radio.pairAny && prefs.getBytes("mac", radio.pairMac, 6) != 6) radio.pairAny = true;
  radio.rate = prefs.getUChar("rate", 0); if (radio.rate >= enr::NRATES) radio.rate = 0;
  radio.onStream = radioStream; radio.onReliable = radioBytes; radio.onHello = heard;
  radio.onLink = [](bool) { fromBridge.st = 0; sendStatus(); };
  radio.begin(streamMem, sizeof streamMem, relMem, sizeof relMem, esp_random());
  setChannel(prefs.getUChar("ch", 6));
  enr::begin(&radio, WIFI_IF_STA);
}

void loop() {
  uint32_t now = millis();
  enr::poll(now);
  fromUsb();
  flushUsb();
  // no bridge on this channel: try the next one
  if (!radio.linked && !radio.connecting && now - radio.lastHelloRxMs > 2 * DWELL_MS && now - hopMs >= DWELL_MS) {
    hopMs = now; setChannel(channel % 13 + 1);
  }
  static bool wasLinked = false;
  if (radio.linked && !wasLinked && prefs.getUChar("ch", 0) != channel) prefs.putUChar("ch", channel);   // start here next time
  wasLinked = radio.linked;
  static uint32_t lastS = 0;
  if (now - lastS >= 1000) { lastS = now; sendStatus(); }
  if (restartPending && (int32_t)(now - restartAt) >= 0) { flushUsb(); delay(50); ESP.restart(); }
  if (!outN && !Serial.available()) delay(1);
}
