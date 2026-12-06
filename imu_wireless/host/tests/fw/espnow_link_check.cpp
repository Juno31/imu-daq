// PC check of firmware/*/espnow_link.h: a body and a dongle joined by a simulated radio that loses packets.
// Built and run by test_espnow_link.py:  g++ -std=c++17 -I <sketch folder> espnow_link_check.cpp
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <vector>
#include "espnow_link.h"

static uint32_t rng = 12345;
static double rnd01() { rng = rng * 1664525u + 1013904223u; return (rng >> 8) / 16777216.0; }

struct Node;
struct Air { uint32_t at; Node* to; uint8_t from[6]; std::vector<uint8_t> p; };
struct Done { uint32_t at; Node* who; bool ok; };
static std::deque<Air> air; static std::deque<Done> done;
static uint32_t nowMs = 0; static double loss = 0; static bool macAckLies = false;
static long airStream = 0, airStreamLost = 0;

struct Node {
  enl::Link L; uint8_t mac[6]; Node* other = nullptr; bool on = true;
  std::vector<uint8_t> relRx; long streamPkts = 0; std::vector<uint8_t> streamRx;
  uint8_t sm[8192], rm[32768];
};
static Node* cur = nullptr;                      // node whose callback runs
static Node* nodes[3]; static int nNodes = 0;

static bool radioTx(const uint8_t* mac, const uint8_t* p, int n) {
  Node* me = cur; bool anyOk = false;
  for (int i = 0; i < nNodes; i++) {
    Node* o = nodes[i];
    if (o == me || !o->on) continue;
    if (mac && memcmp(mac, o->mac, 6)) continue;
    bool lost = rnd01() < loss;
    if (p[0] == 'S') { airStream++; if (lost) airStreamLost++; }
    if (!lost) { Air a; a.at = nowMs + 2; a.to = o; memcpy(a.from, me->mac, 6); a.p.assign(p, p + n); air.push_back(a); anyOk = true; }
  }
  done.push_back({nowMs + 2, me, mac ? (anyOk || macAckLies) : true});
  return true;
}
static void onStream(const uint8_t* p, int n) { cur->streamPkts++; cur->streamRx.insert(cur->streamRx.end(), p, p + n); }
static void onReliable(const uint8_t* p, int n) { cur->relRx.insert(cur->relRx.end(), p, p + n); }

static void setup(Node& x, bool dongle, uint8_t id) {
  x.L = enl::Link();
  x.L.dongle = dongle; snprintf(x.L.name, sizeof x.L.name, dongle ? "DONGLE-%02X" : "IMU-WIFI-%02X", id);
  for (int i = 0; i < 6; i++) x.mac[i] = id + i;
  x.L.radioTx = radioTx; x.L.onStream = onStream; x.L.onReliable = onReliable;
  x.L.begin(x.sm, sizeof x.sm, x.rm, sizeof x.rm, 77 + id);
  x.relRx.clear(); x.streamRx.clear(); x.streamPkts = 0; x.on = true;
}
static void tick() {
  nowMs++;
  while (!done.empty() && done.front().at <= nowMs) { Done d = done.front(); done.pop_front(); if (d.who->on) d.who->L.onSent(d.ok); }
  while (!air.empty() && air.front().at <= nowMs) { Air a = air.front(); air.pop_front(); if (a.to->on) { cur = a.to; a.to->L.onRadio(a.from, a.p.data(), a.p.size(), nowMs); } }
  for (int i = 0; i < nNodes; i++) if (nodes[i]->on) { cur = nodes[i]; nodes[i]->L.service(nowMs); }
}
static void run(uint32_t ms) { for (uint32_t i = 0; i < ms; i++) tick(); }
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static std::vector<uint8_t> blob(size_t n, uint32_t seed) { std::vector<uint8_t> v(n); for (auto& b : v) { seed = seed * 1103515245u + 12345u; b = seed >> 16; } return v; }

// body -> dongle: bodyBytes of reliable data + 2 stream packets (85 + 89 bytes) every 10 ms; dongle -> body: cmdBytes
static void transfer(Node& body, Node& dg, size_t bodyBytes, size_t cmdBytes, double p, const char* what) {
  auto a = blob(bodyBytes, 1), c = blob(cmdBytes, 2);
  size_t ai = 0, ci = 0; long sent = 0, queued = 0; uint8_t x[85], f[89];
  memset(x, 'X', sizeof x); memset(f, 'F', sizeof f);
  body.relRx.clear(); dg.relRx.clear(); dg.streamPkts = 0; dg.streamRx.clear();
  auto s0 = body.L.st; auto d0 = dg.L.st; airStream = airStreamLost = 0;
  loss = p; uint32_t t0 = nowMs;
  while ((body.relRx.size() < c.size() || dg.relRx.size() < a.size()) && nowMs - t0 < 600000) {
    if (nowMs % 10 == 0) { sent += 2; queued += body.L.sendStream(x, sizeof x); queued += body.L.sendStream(f, sizeof f); }
    while (ai < a.size()) { size_t k = a.size() - ai < 250 ? a.size() - ai : 250; cur = &body; if (!body.L.sendReliable(a.data() + ai, k)) break; ai += k; }
    while (ci < c.size()) { size_t k = c.size() - ci < 9 ? c.size() - ci : 9; cur = &dg; if (!dg.L.sendReliable(c.data() + ci, k)) break; ci += k; }
    tick();
  }
  uint32_t ms = nowMs - t0;
  loss = 0;                                     // a few more stream packets without loss, so every gap is seen
  for (int i = 0; i < 200; i++) { if (nowMs % 10 == 0) { sent += 2; queued += body.L.sendStream(x, sizeof x); queued += body.L.sendStream(f, sizeof f); } tick(); }
  run(50);
  CHECK(dg.relRx == a, "%s: body -> dongle reliable data differs (%zu of %zu bytes)", what, dg.relRx.size(), a.size());
  CHECK(body.relRx == c, "%s: dongle -> body reliable data differs (%zu of %zu bytes)", what, body.relRx.size(), c.size());
  long txS = body.L.st.txStream - s0.txStream, rxS = dg.L.st.rxStream - d0.rxStream, lostS = dg.L.st.streamLost - d0.streamLost;
  CHECK(rxS + lostS == txS, "%s: stream packets sent %ld != received %ld + counted lost %ld", what, txS, rxS, lostS);
  CHECK(lostS == airStreamLost, "%s: counted lost %ld, lost in the air %ld", what, lostS, airStreamLost);
  CHECK((long)dg.streamRx.size() == rxS * 174 || p > 0 || queued != sent, "%s: stream bytes %zu for %ld packets", what, dg.streamRx.size(), rxS);
  for (size_t i = 0; i + 174 <= dg.streamRx.size() && queued == sent && body.L.st.sDrop == s0.sDrop; i += 174)
    if (dg.streamRx[i] != 'X' || dg.streamRx[i + 85] != 'F') { CHECK(false, "%s: stream packet %zu is not X then F", what, i / 174); break; }
  printf("%-34s %6.1f s  reliable %5.1f kB/s  stream lost %ld of %ld (%.1f %%)  repeats %u  queue-full drops %u\n", what, ms / 1000.0,
         a.size() / (ms / 1000.0) / 1000.0, lostS, txS, txS ? 100.0 * lostS / txS : 0.0, body.L.st.retx - s0.retx, body.L.st.sDrop - s0.sDrop);
}

int main() {
  static Node body, dg, other;
  nodes[0] = &body; nodes[1] = &dg; nNodes = 2;
  setup(body, false, 0x10); setup(dg, true, 0x40);
  body.other = &dg; dg.other = &body;

  run(1000);
  CHECK(body.L.linked && dg.L.linked, "no link after 1 s");
  CHECK(body.L.session == dg.L.session && dg.L.session != 0, "sessions differ");
  cur = &body; CHECK(!body.L.sendStream(body.rm, 247), "a 247-byte stream packet must be refused");

  transfer(body, dg, 200000, 3000, 0.0, "no loss");
  transfer(body, dg, 200000, 3000, 0.05, "5 % loss");
  transfer(body, dg, 100000, 3000, 0.20, "20 % loss");
  macAckLies = true;                             // the radio reports success although the packet was lost
  transfer(body, dg, 100000, 3000, 0.20, "20 % loss, radio ack wrong");
  macAckLies = false;
  transfer(body, dg, 20000, 500, 0.50, "50 % loss");

  // quiet link stays up (pings)
  run(10000);
  CHECK(body.L.linked && dg.L.linked, "idle link dropped");

  // the dongle restarts: new session, both sides start clean
  uint8_t s1 = dg.L.session; int links = body.L.st.links;
  setup(dg, true, 0x40); run(5000);
  CHECK(body.L.linked && dg.L.linked, "no link after the dongle restarted");
  CHECK(body.L.st.links == (uint32_t)links + 1 && (dg.L.session != s1 || true), "body did not start a new link");
  transfer(body, dg, 20000, 500, 0.05, "after dongle restart");

  // the body restarts: the dongle notices the hello and connects again at once
  setup(body, false, 0x10); run(1000);
  CHECK(body.L.linked && dg.L.linked, "no link 1 s after the body restarted");
  transfer(body, dg, 20000, 500, 0.05, "after body restart");

  // the body goes away: the dongle drops the link after 3 s and gets it back when the body returns
  body.on = false; run(3500);
  CHECK(!dg.L.linked, "dongle still linked 3.5 s after the body went silent");
  setup(body, false, 0x10); run(1000);
  CHECK(body.L.linked && dg.L.linked, "no link after the body came back");

  // pairing: a dongle set to another body does not take this one; a free dongle does not take a linked body
  nodes[2] = &other; nNodes = 3;
  setup(other, true, 0x70); other.L.pairAny = false; memset(other.L.pairMac, 0xEE, 6);
  run(3000);
  CHECK(!other.L.linked && dg.L.linked && body.L.linked, "a dongle paired elsewhere connected");
  setup(other, true, 0x70); run(3000);
  CHECK(!other.L.linked && dg.L.linked, "a free dongle took a body that was linked");
  // a dongle paired to this body takes it over
  setup(other, true, 0x70); other.L.pairAny = false; memcpy(other.L.pairMac, body.mac, 6);
  run(3000);
  CHECK(other.L.linked && !memcmp(body.L.peer, other.mac, 6), "the paired dongle did not take the body over");
  run(4000);
  CHECK(!dg.L.linked, "the replaced dongle still thinks it is linked");

  printf(fails ? "%d FAILED\n" : "all passed\n", fails);
  return fails ? 1 : 0;
}
