// =====================================================================
//  WiFi bridge for the wireless IMU logger - Seeed XIAO ESP32-S3.
//  Passes the Teensy's packets (Serial2, 1 Mbaud) to the PC over TCP, and the PC's commands back.
//
//  WIRING (pin-level drawing: imu_wireless/hardware/wiring.html)
//   XIAO D7 (RX, GPIO44) <- Teensy pin 8 (TX2) | XIAO D6 (TX, GPIO43) -> Teensy pin 7 (RX2)
//   D6 / D7 are also the ESP32's UART0: at power-up the chip prints its boot log on D6. The Teensy ignores it,
//   because it takes commands only as 'C' packets with a checksum.
//   XIAO 5V <- Teensy VIN (5 V from USB / power bank) | XIAO GND - Teensy GND
//   Power the XIAO from 5 V, not from the Teensy's 3V3 pin: WiFi transmit peaks (~350 mA) are more than it can give.
//   Use the XIAO's external antenna (U.FL) if it came with one; the brace and the body block a lot of 2.4 GHz.
//
//  NETWORK
//   - Joins the WiFi in wifi_config.h (copy wifi_config.example.h). No file, or no connection within 15 s:
//     makes its own network "IMU-WIFI-xxxx" (password in AP_PASS), address 192.168.4.1.
//   - TCP server on port 3333: one PC at a time (a new connection replaces the old one).
//   - Every second: a UDP broadcast on port 3334 ("IMUWIFI name=... ip=... port=3333 ..."), so the PC finds it,
//     and mDNS name imu-wifi.local.
//
//  PACKETS (see teensy_imu_wifi.ino): A5 | type | len u16 | payload | Fletcher-16. The bridge reads the Teensy
//  stream packet by packet, so it can add its own 'B' status packets in between without splitting one.
//  PC -> Teensy packets are passed on unchanged ('C' command packets). 'Z' packets are for the bridge itself:
//  payload "restart" restarts the XIAO (answered with "@bridge restarting" first; the PC reconnects by itself).
//
//  BOARD: XIAO_ESP32S3 (esp32 by Espressif 3.x), USB Mode "Hardware CDC and JTAG", USB CDC On Boot "Enabled"
//  (arduino-cli: USBMode=hwcdc,CDCOnBoot=default). With CDC off, Serial would be UART0 = D6 / D7, the Teensy link.
// =====================================================================
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESPmDNS.h>

#if __has_include("wifi_config.h")
#include "wifi_config.h"
#endif
#ifndef WIFI_SSID
#define WIFI_SSID ""                 // empty: always make the bridge's own network
#endif
#ifndef WIFI_PASS
#define WIFI_PASS ""
#endif
#ifndef AP_PASS
#define AP_PASS "imu12345"           // own network password (at least 8 characters)
#endif
#ifndef AP_CHANNEL
#define AP_CHANNEL 6
#endif

#define BRIDGE_VERSION "1.1"
const int      PIN_RX = 44;          // D7 <- Teensy TX2 (pin 8)
const int      PIN_TX = 43;          // D6 -> Teensy RX2 (pin 7)
const uint32_t LINK_BAUD = 1000000;  // = LINK_BAUD in teensy_imu_wifi.ino
const uint16_t TCP_PORT = 3333, BEACON_PORT = 3334;
const int      LED = LED_BUILTIN;    // XIAO ESP32-S3 user LED (GPIO21), on when low
const uint16_t MAX_PAYLOAD = 1024;

HardwareSerial teensy(1);            // UART1 on D6 / D7
WiFiServer server(TCP_PORT);
WiFiClient client;
WiFiUDP udp;
char name[24];
bool apMode = false;
uint32_t badPkts = 0, goodPkts = 0, pktsToPc = 0, bytesToPc = 0, bytesToTeensy = 0, clients = 0, pcDrops = 0;

// ---------------- Teensy -> PC: whole packets ----------------
static uint8_t out[8192]; static size_t outN = 0;   // packets waiting to go to the PC in one TCP write
struct Parser { uint8_t st = 0; uint16_t len = 0, got = 0; uint8_t pkt[6 + MAX_PAYLOAD]; uint16_t n = 0; } P;

void queuePkt(const uint8_t* p, size_t n) {
  if (!client || !client.connected()) return;       // no PC: drop (the Teensy keeps the SD copy)
  if (outN + n > sizeof out) { pcDrops++; return; }
  memcpy(out + outN, p, n); outN += n; pktsToPc++;
}

void feed(uint8_t c) {
  switch (P.st) {
    case 0: if (c == 0xA5) { P.n = 0; P.pkt[P.n++] = c; P.st = 1; } return;
    case 1: P.pkt[P.n++] = c; P.st = 2; return;                       // type
    case 2: P.pkt[P.n++] = c; P.len = c; P.st = 3; return;
    case 3: P.pkt[P.n++] = c; P.len |= c << 8; P.got = 0;
            if (P.len > MAX_PAYLOAD) { badPkts++; P.st = 0; } else P.st = P.len ? 4 : 5; return;
    case 4: P.pkt[P.n++] = c; if (++P.got == P.len) P.st = 5; return;
    case 5: P.pkt[P.n++] = c; P.st = 6; return;
    case 6: {
      P.pkt[P.n++] = c; P.st = 0;
      uint8_t s1 = 0, s2 = 0;
      for (int i = 1; i < 4 + P.len; i++) { s1 += P.pkt[i]; s2 += s1; }
      if (s1 != P.pkt[P.n - 2] || s2 != P.pkt[P.n - 1]) { badPkts++; return; }
      goodPkts++;
      queuePkt(P.pkt, P.n);
      return;
    }
  }
}

void sendPkt(uint8_t type, const char* text) {               // the bridge's own packet
  uint16_t n = strlen(text); if (n > MAX_PAYLOAD) n = MAX_PAYLOAD;
  uint8_t b[6 + MAX_PAYLOAD]; b[0] = 0xA5; b[1] = type; b[2] = n; b[3] = n >> 8; memcpy(b + 4, text, n);
  uint8_t s1 = 0, s2 = 0; for (int i = 1; i < 4 + n; i++) { s1 += b[i]; s2 += s1; }
  b[4 + n] = s1; b[5 + n] = s2;
  queuePkt(b, n + 6);
}

// ---------------- PC -> Teensy: whole packets, 'Z' kept for the bridge ----------------
struct PcParser { uint8_t st = 0; uint16_t len = 0, got = 0; uint8_t pkt[6 + 64]; uint16_t n = 0; } Q;
bool restartPending = false; uint32_t restartAt = 0;

void bridgeCmd(const char* cmd, uint16_t n) {
  if (n == 7 && !memcmp(cmd, "restart", 7)) {
    sendPkt('T', "@bridge restarting");
    restartPending = true; restartAt = millis() + 200;   // the answer goes out first
  }
}

void feedPc(uint8_t c) {
  switch (Q.st) {
    case 0: if (c == 0xA5) { Q.n = 0; Q.pkt[Q.n++] = c; Q.st = 1; } return;   // bytes outside packets are dropped
    case 1: Q.pkt[Q.n++] = c; Q.st = 2; return;
    case 2: Q.pkt[Q.n++] = c; Q.len = c; Q.st = 3; return;
    case 3: Q.pkt[Q.n++] = c; Q.len |= c << 8; Q.got = 0;
            if (Q.len > sizeof Q.pkt - 6) { Q.st = 0; return; } Q.st = Q.len ? 4 : 5; return;
    case 4: Q.pkt[Q.n++] = c; if (++Q.got == Q.len) Q.st = 5; return;
    case 5: Q.pkt[Q.n++] = c; Q.st = 6; return;
    case 6: {
      Q.pkt[Q.n++] = c; Q.st = 0;
      if (Q.pkt[1] == 'Z') {
        uint8_t s1 = 0, s2 = 0;
        for (int i = 1; i < 4 + Q.len; i++) { s1 += Q.pkt[i]; s2 += s1; }
        if (s1 == Q.pkt[Q.n - 2] && s2 == Q.pkt[Q.n - 1]) bridgeCmd((const char*)Q.pkt + 4, Q.len);
        return;
      }
      teensy.write(Q.pkt, Q.n); bytesToTeensy += Q.n;        // the Teensy checks the checksum itself
      return;
    }
  }
}

void flushToPc() {
  if (!outN) return;
  if (!client || !client.connected()) { outN = 0; return; }
  size_t w = client.write(out, outN);
  if (w < outN) memmove(out, out + w, outN - w);
  outN -= w; bytesToPc += w;
}

// ---------------- status text ----------------
void statusText(char* b, size_t n) {
  snprintf(b, n, "@bridge name=%s ver=%s mode=%s ssid=%s ip=%s rssi=%d ch=%d port=%u rx=%lu bad=%lu to_teensy=%lu drops=%lu up_s=%lu client=%d",
           name, BRIDGE_VERSION, apMode ? "ap" : "sta", apMode ? name : WiFi.SSID().c_str(),
           (apMode ? WiFi.softAPIP() : WiFi.localIP()).toString().c_str(), apMode ? 0 : WiFi.RSSI(),
           WiFi.channel(), TCP_PORT, (unsigned long)goodPkts, (unsigned long)badPkts, (unsigned long)bytesToTeensy, (unsigned long)pcDrops, (unsigned long)(millis() / 1000),
           client && client.connected() ? 1 : 0);
}

void startWifi() {
  WiFi.persistent(false);
  if (strlen(WIFI_SSID)) {
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(name);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.printf("joining %s", WIFI_SSID);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 15000) { delay(250); Serial.print("."); digitalWrite(LED, !digitalRead(LED)); }
    Serial.println();
    if (WiFi.status() == WL_CONNECTED) {
      WiFi.setAutoReconnect(true);
      Serial.printf("WiFi: %s, address %s, RSSI %d dBm\n", WIFI_SSID, WiFi.localIP().toString().c_str(), WiFi.RSSI());
      return;
    }
    Serial.println("WiFi: no connection, making the bridge's own network instead");
    WiFi.disconnect(true);
  }
  apMode = true;
  WiFi.mode(WIFI_AP);
  WiFi.softAP(name, AP_PASS, AP_CHANNEL);
  Serial.printf("WiFi: own network %s (password %s), address %s\n", name, AP_PASS, WiFi.softAPIP().toString().c_str());
}

void setup() {
  Serial.begin(115200);
  pinMode(LED, OUTPUT); digitalWrite(LED, HIGH);
  teensy.setRxBufferSize(32768);                     // ~0.3 s of a full-speed SD download if the WiFi pauses
  teensy.begin(LINK_BAUD, SERIAL_8N1, PIN_RX, PIN_TX);
  uint64_t mac = ESP.getEfuseMac();                 // factory MAC (WiFi.macAddress() is all zeros before WiFi starts)
  snprintf(name, sizeof name, "IMU-WIFI-%02X%02X", (unsigned)((mac >> 32) & 0xFF), (unsigned)((mac >> 40) & 0xFF));
  delay(300);
  Serial.printf("%s bridge %s\n", name, BRIDGE_VERSION);
  startWifi();
  WiFi.setSleep(false);                             // no power save: steady latency for the live view
  server.begin(); server.setNoDelay(true);
  if (MDNS.begin("imu-wifi")) MDNS.addService("imuwifi", "tcp", TCP_PORT);
  udp.begin(BEACON_PORT);
}

void loop() {
  // a new PC connection replaces the old one
  if (server.hasClient()) {
    WiFiClient c = server.accept();
    if (client) client.stop();
    client = c; client.setNoDelay(true); outN = 0; clients++;
    Serial.printf("PC connected from %s\n", client.remoteIP().toString().c_str());
    char b[300]; statusText(b, sizeof b); sendPkt('B', b);
  }
  // Teensy -> PC
  static uint8_t rx[2048];
  int n = teensy.available();
  if (n > 0) { n = teensy.read(rx, n < (int)sizeof rx ? n : sizeof rx); for (int i = 0; i < n; i++) feed(rx[i]); }
  flushToPc();
  // PC -> Teensy
  if (client && client.connected()) {
    uint8_t b[256]; int m;
    while ((m = client.available()) > 0) { m = client.read(b, m < (int)sizeof b ? m : sizeof b); if (m <= 0) break; for (int i = 0; i < m; i++) feedPc(b[i]); }
  }
  // once a second: status to the PC, beacon to the network, LED
  static uint32_t lastS = 0;
  if (millis() - lastS >= 1000) {
    lastS = millis();
    char b[300]; statusText(b, sizeof b);
    sendPkt('B', b);
    IPAddress bc = apMode ? IPAddress(192, 168, 4, 255) : WiFi.broadcastIP();
    udp.beginPacket(bc, BEACON_PORT); udp.printf("IMUWIFI %s", b + 8); udp.endPacket();   // drop "@bridge "
    static uint8_t k = 0;
    if (++k % 2 == 0 && Serial) Serial.println(b);   // USB (Arduino Serial Monitor): the same status every 2 s
  }
  if (restartPending && (int32_t)(millis() - restartAt) >= 0) {
    flushToPc(); delay(50);
    if (client) client.stop();
    Serial.println("restarting (asked by the PC)");
    ESP.restart();
  }
  bool pc = client && client.connected();
  digitalWrite(LED, pc ? LOW : ((millis() / 500) & 1) ? LOW : HIGH);   // on = PC connected, blinking = waiting
  if (!n) delay(1);
}
