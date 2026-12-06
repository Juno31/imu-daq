// =====================================================================
//  ESP-NOW radio for espnow_link.h (ESP32 Arduino core 3.x). The same file is in esp32_wifi_bridge and
//  esp32_espnow_dongle: keep the two copies identical (host/tests/test_espnow_link.py checks it).
//
//  - The receive and send callbacks run in the Wi-Fi task (Espressif: no lengthy work there, post to a queue):
//    received packets go into a queue, the send result into a flag; enr::poll() in loop() hands both to the link.
//  - Tx rate codes (the dongle's setting, sent to the body in its connect packet; each side sets its own tx rate):
//    0 = 1 Mbps (ESP-NOW default, longest range) | 1 = 2 Mbps | 2 = 5.5 Mbps | 3 = 11 Mbps (802.11b)
//    4 = 6 Mbps | 5 = 12 Mbps | 6 = 24 Mbps (802.11g). Faster = less air time per packet, shorter range.
// =====================================================================
#pragma once
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include "espnow_link.h"

namespace enr {

struct RxPkt { uint8_t mac[6]; int8_t rssi; uint8_t n; uint8_t d[enl::MAX_PKT]; };
const uint8_t BCAST[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
const int NRATES = 7;
const char* const RATE_NAME[NRATES] = {"1M", "2M", "5.5M", "11M", "6M", "12M", "24M"};

QueueHandle_t rxq = nullptr;
volatile uint8_t sentFlag = 0;                 // 1 = delivered (radio ack), 2 = not delivered
volatile uint32_t rxOverrun = 0;               // packets dropped because loop() did not empty the queue in time
enl::Link* link = nullptr;
wifi_interface_t ifidx = WIFI_IF_STA;
int8_t rssiNow = 0;                            // of the packet being handled (for the link's onHello)
int8_t rssiPeer = 0;                           // last packet from the linked peer
uint8_t rateNow = 0;
bool ready = false;

inline void onRecv(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (!rxq || len < enl::HDR || len > enl::MAX_PKT) return;
  RxPkt p;
  memcpy(p.mac, info->src_addr, 6);
  p.rssi = info->rx_ctrl ? info->rx_ctrl->rssi : 0;
  p.n = len; memcpy(p.d, data, len);
  if (xQueueSend(rxq, &p, 0) != pdTRUE) rxOverrun = rxOverrun + 1;
}

inline void addPeer(const uint8_t* mac) {
  if (esp_now_is_peer_exist(mac)) return;
  esp_now_peer_info_t pi = {};
  memcpy(pi.peer_addr, mac, 6);
  pi.channel = 0;                              // 0 = the channel the radio is on
  pi.ifidx = ifidx;
  pi.encrypt = false;
  esp_now_add_peer(&pi);
}

inline void setRate(const uint8_t* mac, uint8_t code) {
  static const wifi_phy_rate_t R[NRATES] = {WIFI_PHY_RATE_1M_L, WIFI_PHY_RATE_2M_L, WIFI_PHY_RATE_5M_L, WIFI_PHY_RATE_11M_L,
                                            WIFI_PHY_RATE_6M, WIFI_PHY_RATE_12M, WIFI_PHY_RATE_24M};
  if (code >= NRATES) code = 0;
  rateNow = code;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
  esp_now_rate_config_t rc = {};
  rc.phymode = code < 4 ? WIFI_PHY_MODE_11B : WIFI_PHY_MODE_11G;
  rc.rate = R[code];
  esp_now_set_peer_rate_config(mac, &rc);
#else
  (void)mac;
  esp_wifi_config_espnow_rate(ifidx, R[code]);
#endif
}

inline bool radioTx(const uint8_t* mac, const uint8_t* p, int n) {
  return esp_now_send(mac ? mac : BCAST, p, n) == ESP_OK;
}

inline void onPeer(const uint8_t* mac, uint8_t rate) { addPeer(mac); setRate(mac, rate); }

// Wi-Fi must be started (WiFi.mode / softAP / begin) before this. iface: the interface ESP-NOW sends on.
inline bool begin(enl::Link* l, wifi_interface_t iface) {
  link = l; ifidx = iface;
  if (!rxq) rxq = xQueueCreate(24, sizeof(RxPkt));
  if (esp_now_init() != ESP_OK) return false;
  esp_now_register_recv_cb(onRecv);
  // The send callback's first argument changed in ESP-IDF 5.5 (peer address -> tx info); `auto` takes either.
  esp_now_register_send_cb([](auto*, esp_now_send_status_t s) { sentFlag = s == ESP_NOW_SEND_SUCCESS ? 1 : 2; });
  addPeer(BCAST);
  l->radioTx = radioTx; l->onPeer = onPeer;
  ready = true;
  return true;
}

// Every loop(): results and packets from the Wi-Fi task -> the link, then let the link send.
inline void poll(uint32_t now) {
  if (!ready) return;
  uint8_t f = sentFlag;
  if (f) { sentFlag = 0; link->onSent(f == 1); }
  RxPkt p;
  for (int k = 0; k < 24 && xQueueReceive(rxq, &p, 0) == pdTRUE; k++) {
    rssiNow = p.rssi;
    if (link->linked && !memcmp(p.mac, link->peer, 6)) rssiPeer = p.rssi;
    link->onRadio(p.mac, p.d, p.n, now);
  }
  link->service(now);
}

inline void macText(const uint8_t* m, char* out) {     // 12 hex digits + 0
  for (int i = 0; i < 6; i++) sprintf(out + 2 * i, "%02X", m[i]);
}

}  // namespace enr
