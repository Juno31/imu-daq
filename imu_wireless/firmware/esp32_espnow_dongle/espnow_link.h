// =====================================================================
//  ESP-NOW link between the body module (XIAO ESP32-S3, esp32_wifi_bridge) and the USB dongle on the PC
//  (XIAO ESP32-C3, esp32_espnow_dongle). The same file is in both sketch folders: keep the two copies identical
//  (host/tests/test_espnow_link.py checks it, and runs this code on the PC against a simulated lossy radio).
//
//  No Arduino or ESP-IDF calls in here: the sketch gives the radio (radioTx, onSent, onRadio) and the time (ms).
//
//  WHY: ESP-NOW has no delivery guarantee above the radio's own acknowledgement (Espressif: "It is not guaranteed
//  that application layer can receive the data"; they recommend an application ack, retransmission and sequence
//  numbers). The PC protocol was written for TCP, which never loses or reorders anything: one missing SD chunk ends
//  a download, one missing command is a failed Start. So the radio hop carries two kinds of traffic:
//   - STREAM   whole 'F' / 'X' packets (live frames). Sent once, never repeated: an old frame is worth less than the
//              next one, and the SD card has every frame. Numbered, so the receiver counts what was lost.
//   - RELIABLE everything else, as an ordered byte stream ('T' text, 'D' SD chunks, 'B' status one way; 'C' / 'Z'
//              commands the other way). One segment at a time, repeated until its ack arrives (stop-and-wait).
//
//  RADIO PACKET (ESP-NOW v1.0 payload, at most 250 bytes):  kind u8 | session u8 | seq u16 LE | data (0..246)
//    'H' hello    body -> everyone, every 100 ms while it has no dongle (1 s while it has one). seq = the body's
//                 WiFi channel (a hello can be heard one channel off). data: linked u8, name
//    'C' connect  dongle -> body. session = a new number chosen by the dongle. data: tx rate code u8, name
//    'K' connect ack, body -> dongle (same session). Both sides start at seq 0.
//    'S' stream   seq counts stream packets. data: whole link packets (A5 ...), never split
//    'R' reliable seq counts segments. data: the next bytes of the reliable byte stream
//    'A' ack      seq = the reliable segment the sender of the ack expects next
//    'P' ping     when nothing else was sent for 500 ms (keeps the link alive)
//  A packet with another session, or from another address than the peer, is ignored. Nothing heard from the peer
//  for 3 s: the link is down, both queues are emptied, the body says hello again and the dongle connects again.
//  One radio packet is in the air at a time: the next one goes out after onSent() of the last (Espressif's advice).
// =====================================================================
#pragma once
#include <stdint.h>
#include <string.h>

namespace enl {

const int MAX_PKT = 250, HDR = 4, MAX_DATA = MAX_PKT - HDR;
const uint32_t RTO_MS = 30;             // reliable segment sent again when its ack has not come by then
const uint32_t HELLO_MS = 100, HELLO_LINKED_MS = 1000, CONNECT_MS = 200, PING_MS = 500;
const uint32_t LOST_MS = 3000;          // nothing from the peer for this long: link down
const uint32_t TX_STUCK_MS = 200;       // no onSent() for this long: the radio is taken as free again
const int CONNECT_TRIES = 15;

struct Ring {                           // byte queue in a buffer given by the sketch
  uint8_t* b = nullptr; uint32_t cap = 0, head = 0, n = 0;
  void init(uint8_t* mem, uint32_t size) { b = mem; cap = size; head = n = 0; }
  void clear() { head = n = 0; }
  uint32_t room() const { return cap - n; }
  bool put(const uint8_t* p, uint32_t len) {
    if (len > room()) return false;
    uint32_t t = (head + n) % cap, first = len < cap - t ? len : cap - t;
    memcpy(b + t, p, first); memcpy(b, p + first, len - first); n += len;
    return true;
  }
  void peek(uint8_t* dst, uint32_t len, uint32_t off = 0) const {
    uint32_t s = (head + off) % cap, first = len < cap - s ? len : cap - s;
    memcpy(dst, b + s, first); memcpy(dst + first, b, len - first);
  }
  void drop(uint32_t len) { head = (head + len) % cap; n -= len; }
};

struct Stats {
  uint32_t txStream = 0, txRel = 0, retx = 0, txFail = 0;      // packets sent; reliable repeats; radio said "not delivered"
  uint32_t rxStream = 0, rxRel = 0, rxDup = 0;                 // packets received; reliable repeats received
  uint32_t streamLost = 0, streamLate = 0;                     // stream packets missing (gaps in seq) / out of order
  uint32_t sDrop = 0, rDrop = 0;                               // link packets not queued: stream / reliable queue full
  uint32_t links = 0;                                          // times the link came up
};

class Link {
 public:
  // ---- set by the sketch before begin() ----
  bool dongle = false;                                         // false = body module
  char name[24] = "";
  bool (*radioTx)(const uint8_t* mac, const uint8_t* p, int n) = nullptr;   // mac nullptr = broadcast; true = handed over
  void (*onStream)(const uint8_t* p, int n) = nullptr;         // whole link packets
  void (*onReliable)(const uint8_t* p, int n) = nullptr;       // next bytes of the reliable stream, in order, once
  void (*onPeer)(const uint8_t* mac, uint8_t rate) = nullptr;  // register this peer with the radio, set the tx rate
  void (*onLink)(bool up) = nullptr;
  void (*onHello)(const uint8_t* mac, const char* name, bool linked, uint16_t tag) = nullptr;   // dongle: every body heard
  uint16_t helloTag = 0;                                       // body: sent in every hello (its WiFi channel)
  // dongle only: which body to connect to, and the tx rate both sides use
  bool pairAny = true; uint8_t pairMac[6] = {0};
  uint8_t rate = 0;

  // ---- state the sketch may read ----
  bool linked = false, connecting = false;
  uint8_t peer[6] = {0}, session = 0;
  Stats st;
  uint32_t lastRxMs = 0, lastHelloRxMs = 0;

  void begin(uint8_t* streamMem, uint32_t streamSize, uint8_t* relMem, uint32_t relSize, uint32_t seed) {
    str.init(streamMem, streamSize); rel.init(relMem, relSize);
    rnd = seed ? seed : 1; resetData();
  }

  // Queue one whole link packet. false = not linked, too long for one radio packet, or the queue is full.
  bool sendStream(const uint8_t* p, int n) {
    if (!linked || n > MAX_DATA) return false;
    if (str.room() < (uint32_t)n + 2) { st.sDrop++; return false; }
    uint8_t l[2] = {(uint8_t)n, (uint8_t)(n >> 8)};
    str.put(l, 2); str.put(p, n);
    return true;
  }
  // Queue bytes of the reliable stream (all or nothing).
  bool sendReliable(const uint8_t* p, int n) {
    if (!linked) return false;
    if (!rel.put(p, n)) { st.rDrop++; return false; }
    return true;
  }
  uint32_t reliableQueued() const { return rel.n + (inflight ? inflightLen : 0); }
  uint32_t streamQueued() const { return str.n; }

  // The radio finished the last packet. ok = the receiver's radio acknowledged it (always true for broadcasts).
  void onSent(bool ok) {
    busy = false;
    if (!ok) { st.txFail++; if (lastKind == 'R' && inflight) needSend = true; }
  }

  // A radio packet arrived (call from the main loop, not from the Wi-Fi task).
  void onRadio(const uint8_t* mac, const uint8_t* p, int n, uint32_t now) {
    if (n < HDR) return;
    uint8_t kind = p[0], sess = p[1];
    uint16_t seq = p[2] | (p[3] << 8);
    const uint8_t* d = p + HDR; int dn = n - HDR;
    if (kind == 'H') {
      if (!dongle || dn < 1) return;
      bool peerLinked = d[0] != 0;
      if (onHello) { char nm[24]; int k = dn - 1 < 23 ? dn - 1 : 23; memcpy(nm, d + 1, k); nm[k] = 0; onHello(mac, nm, peerLinked, seq); }
      if (!(pairAny || !memcmp(mac, pairMac, 6))) return;
      lastHelloRxMs = now;
      if (linked) {
        if (memcmp(mac, peer, 6) || peerLinked) return;
        drop();                                                // our body restarted: connect again
      }
      if (peerLinked && pairAny) return;                       // somebody else's body: leave it alone
      if (!connecting || memcmp(mac, peer, 6)) {
        memcpy(peer, mac, 6); session = newSession(); connecting = true; tries = 0;
        if (onPeer) onPeer(peer, rate);
        lastCtlMs = now - CONNECT_MS;
      }
      return;
    }
    if (kind == 'C') {
      if (dongle) return;
      bool same = linked && sess == session && !memcmp(mac, peer, 6);
      memcpy(peer, mac, 6); rate = dn ? d[0] : 0;
      if (onPeer) onPeer(peer, rate);
      if (!same) {
        if (linked && onLink) onLink(false);
        resetData(); session = sess; linked = true; st.links++;
        if (onLink) onLink(true);
      }
      lastRxMs = now; pendK = true;
      return;
    }
    if (kind == 'K') {
      if (!dongle || !connecting || sess != session || memcmp(mac, peer, 6)) return;
      connecting = false; resetData(); linked = true; lastRxMs = now; st.links++;
      if (onLink) onLink(true);
      return;
    }
    if (!linked || sess != session || memcmp(mac, peer, 6)) return;
    lastRxMs = now;
    if (kind == 'S') {
      uint16_t diff = seq - rxStreamNext;
      if (diff < 0x8000) { st.streamLost += diff; rxStreamNext = seq + 1; } else st.streamLate++;
      st.rxStream++;
      if (onStream && dn) onStream(d, dn);
    } else if (kind == 'R') {
      if (seq == rxRelNext) { rxRelNext++; st.rxRel++; if (onReliable && dn) onReliable(d, dn); } else st.rxDup++;
      pendAck = true;
    } else if (kind == 'A') {
      if (inflight && seq == (uint16_t)(inflightSeq + 1)) inflight = false;
    }
  }

  // Call often (every loop). Sends at most one radio packet.
  void service(uint32_t now) {
    if (linked && now - lastRxMs > LOST_MS) drop();
    if (busy) { if (now - txStartMs < TX_STUCK_MS) return; busy = false; }
    uint8_t pk[MAX_PKT];
    if (!linked) {
      if (dongle) {
        if (connecting && now - lastCtlMs >= CONNECT_MS) {
          if (++tries > CONNECT_TRIES) { connecting = false; return; }
          pk[HDR] = rate; int k = strlen(name); memcpy(pk + HDR + 1, name, k);
          send('C', 0, pk, 1 + k, peer, now); lastCtlMs = now;
        }
      } else if (now - lastCtlMs >= HELLO_MS) { hello(pk, now); }
      return;
    }
    if (pendK) { pendK = false; send('K', 0, pk, 0, peer, now); return; }
    if (pendAck) { pendAck = false; send('A', rxRelNext, pk, 0, peer, now); return; }
    if (!dongle && now - lastCtlMs >= HELLO_LINKED_MS) { hello(pk, now); return; }
    if (!inflight && rel.n) {
      inflightLen = rel.n < (uint32_t)MAX_DATA ? rel.n : MAX_DATA;
      rel.peek(inflightBuf, inflightLen); rel.drop(inflightLen);
      inflight = true; inflightSeq = txRelSeq++; needSend = true; relTries = 0;
    }
    bool relDue = inflight && (needSend || now - relSentMs >= RTO_MS), strDue = str.n > 0;
    if (relDue && (!strDue || !lastWasRel)) {                  // take turns with the stream when both wait
      memcpy(pk + HDR, inflightBuf, inflightLen);
      needSend = false; relSentMs = now; lastWasRel = true;
      if (relTries++) st.retx++;
      st.txRel++;
      if (!send('R', inflightSeq, pk, inflightLen, peer, now)) needSend = true;
      return;
    }
    if (strDue) {
      int used = 0;
      while (str.n) {
        uint8_t l[2]; str.peek(l, 2); int len = l[0] | (l[1] << 8);
        if (used + len > MAX_DATA) break;
        str.peek(pk + HDR + used, len, 2); str.drop(len + 2); used += len;
      }
      lastWasRel = false; st.txStream++;
      send('S', txStreamSeq++, pk, used, peer, now);
      return;
    }
    if (now - lastTxMs >= PING_MS) send('P', 0, pk, 0, peer, now);
  }

  void drop() {                                               // link down (also: the sketch changed the pairing)
    bool was = linked;
    linked = false; connecting = false; resetData();
    if (was && onLink) onLink(false);
  }

 private:
  Ring str, rel;
  bool busy = false, pendK = false, pendAck = false, inflight = false, needSend = false, lastWasRel = false;
  uint8_t lastKind = 0, inflightBuf[MAX_DATA];
  uint32_t inflightLen = 0, relSentMs = 0, relTries = 0, txStartMs = 0, lastTxMs = 0, lastCtlMs = 0, rnd = 1;
  uint16_t txStreamSeq = 0, txRelSeq = 0, rxStreamNext = 0, rxRelNext = 0, inflightSeq = 0;
  int tries = 0;

  void resetData() {
    str.clear(); rel.clear();
    inflight = needSend = pendAck = pendK = lastWasRel = false;
    txStreamSeq = txRelSeq = rxStreamNext = rxRelNext = 0;
  }
  uint8_t newSession() {
    do { rnd = rnd * 1664525u + 1013904223u; } while ((uint8_t)(rnd >> 24) == session || (uint8_t)(rnd >> 24) == 0);
    return rnd >> 24;
  }
  void hello(uint8_t* pk, uint32_t now) {
    pk[HDR] = linked ? 1 : 0; int k = strlen(name); memcpy(pk + HDR + 1, name, k);
    send('H', helloTag, pk, 1 + k, nullptr, now); lastCtlMs = now;
  }
  bool send(uint8_t kind, uint16_t seq, uint8_t* pk, int dn, const uint8_t* mac, uint32_t now) {
    pk[0] = kind; pk[1] = session; pk[2] = seq; pk[3] = seq >> 8;
    lastKind = kind;
    if (!radioTx || !radioTx(mac, pk, HDR + dn)) { st.txFail++; return false; }
    busy = true; txStartMs = lastTxMs = now;
    return true;
  }
};

}  // namespace enl
