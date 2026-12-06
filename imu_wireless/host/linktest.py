"""Link test: measures the link between the board and the PC for some seconds, on whatever link is connected
(USB dongle / ESP-NOW, WiFi, or the Teensy's USB cable), so the links and the places can be compared.

    frames      frames expected (from the board's own frame numbers) / received / lost, longest gap
    delay       how late frames arrive compared with the fastest ones: PC arrival time minus the board's frame time,
                with the clock offset and drift taken out by a straight-line fit, zero = the 1st percentile.
                It shows jitter and queueing, not the fixed part of the delay (the two clocks are not synchronized).
    ping        round trip of a command: 'p' sent, '@pong' back, 4 times a second (PC -> link -> Teensy and back).
                Half of it is an upper bound for the one-way delay of a command.
    radio       with the dongle: its own counters over the test (stream packets lost, repeats), the bridge's
                counters, and the signal strength at both ends
    throughput  bytes per second that arrived at the PC

Times are taken with time.perf_counter(): on Windows time.time() moves in steps of up to 15.6 ms, which would show up
as delay and hide the ping time (seen on the lab PC, 2026-12-06).

App.linktest.start(...) runs it in a thread; the result is saved as data/link_tests/<time>_<label>.json.
"""
import json
import os
import re
import statistics
import threading
import time


def _pct(v, q):
    if not v:
        return None
    s = sorted(v)
    k = (len(s) - 1) * q / 100.0
    lo, hi = int(k), min(int(k) + 1, len(s) - 1)
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def _delta(a, b, keys):
    out = {}
    for k in keys:
        try:
            out[k] = int(b.get(k)) - int(a.get(k))
        except (TypeError, ValueError):
            pass
    return out


def frame_stats(frames, frame_us):
    """frames: [(pc_time_s, frame number, board t_us)] in arrival order -> the "frames" and "delay" parts."""
    if len(frames) < 2:
        return {"received": len(frames), "expected": len(frames), "lost": 0, "loss_pct": None}, None
    nums = [f[1] for f in frames]
    expected = nums[-1] - nums[0] + 1
    gaps = [b - a - 1 for a, b in zip(nums, nums[1:]) if b - a > 1]
    fr = {"received": len(frames), "expected": expected, "lost": expected - len(frames),
          "loss_pct": round(100.0 * (expected - len(frames)) / expected, 3) if expected > 0 else None,
          "gaps": len(gaps), "longest_gap_frames": max(gaps) if gaps else 0,
          "longest_gap_ms": round(max(gaps) * frame_us / 1000.0, 1) if gaps else 0.0}
    # delay above the fastest frames: d = pc - t_board, minus its straight-line fit over the board time
    t = [f[2] / 1e6 for f in frames]
    d = [f[0] - x for f, x in zip(frames, t)]
    mt, md = statistics.fmean(t), statistics.fmean(d)
    den = sum((x - mt) ** 2 for x in t)
    slope = sum((x - mt) * (y - md) for x, y in zip(t, d)) / den if den > 0 else 0.0
    r = [(y - md - slope * (x - mt)) * 1000.0 for x, y in zip(t, d)]
    base = _pct(r, 1)
    r = [x - base for x in r]
    delay = {"p50_ms": round(_pct(r, 50), 2), "p95_ms": round(_pct(r, 95), 2), "p99_ms": round(_pct(r, 99), 2),
             "max_ms": round(max(r), 2), "clock_drift_ppm": round(slope * 1e6, 1)}
    return fr, delay


class LinkTest:
    PING_S = 0.25

    def __init__(self, app, folder):
        self.app, self.folder = app, folder
        self.lock = threading.Lock()
        self.running = False
        self.t0 = self.seconds = 0.0
        self.frames, self.pings, self.rssi = [], [], []
        self.ping_sent = None
        self.pings_sent = 0
        self.result = None
        self.error = None

    # ---- hooks from the server (cheap when no test runs) ----
    def on_frame(self, pc, frame, t_us):
        if self.running:
            self.frames.append((time.perf_counter(), frame, t_us))

    def on_pong(self, pc):
        if self.running:
            with self.lock:
                if self.ping_sent is not None:
                    self.pings.append((time.perf_counter() - self.ping_sent) * 1000.0)
                    self.ping_sent = None

    def on_status(self):
        if self.running:
            a = self.app
            num = lambda v: int(v) if re.fullmatch(r"-?\d+", str(v or "")) else None
            self.rssi.append((num((a.dongle or {}).get("rssi")), num((a.bridge or {}).get("now_rssi")), num((a.bridge or {}).get("rssi"))))

    # ---- run ----
    def start(self, seconds=30, extras=None, label=""):
        a = self.app
        if self.running:
            raise RuntimeError("a link test is already running")
        if not a.link.connected:
            raise RuntimeError("no board connected")
        if a.dump is not None:
            raise RuntimeError("an SD file is being fetched")
        recording = a.rec is not None and not a.rec.closed
        if recording and extras is not None:
            extras = None                                # never change the stream of a running recording
        seconds = max(5.0, min(600.0, float(seconds)))
        with self.lock:
            self.running, self.error, self.result = True, None, None
            self.frames, self.pings, self.rssi, self.ping_sent, self.pings_sent = [], [], [], None, 0
            self.t0, self.seconds = time.time(), seconds
        threading.Thread(target=self._run, args=(seconds, extras, re.sub(r"[^A-Za-z0-9_-]+", "_", label or "")[:40]),
                         daemon=True, name="linktest").start()
        return {"ok": True}

    def _run(self, seconds, extras, label):
        a = self.app
        try:
            was = a.extras_on
            if extras is not None and extras != was:
                a.set_extras(extras)
                time.sleep(0.5)
            with self.lock:
                self.frames, self.pings, self.rssi = [], [], []
            snap = lambda: (dict(a.dongle or {}), dict(a.bridge or {}), dict(a.stat or {}), a.link.rx_bytes, a.link.parser.bad,
                            a.link_drops)
            d0, b0, s0, rx0, bad0, drops0 = snap()
            t0, p0 = time.time(), time.perf_counter()
            self.t0 = t0
            while time.time() - t0 < seconds and a.link.connected:
                with self.lock:
                    self.ping_sent = time.perf_counter()   # an unanswered ping is simply replaced by the next one
                    self.pings_sent += 1
                a.link.send("p")
                time.sleep(self.PING_S)
            dur = time.time() - t0
            time.sleep(1.2)                               # the last status packets (counters) of the test window
            d1, b1, s1, rx1, bad1, drops1 = snap()
            with self.lock:
                frames, pings, rssi, sent = list(self.frames), list(self.pings), list(self.rssi), self.pings_sent
                self.running = False
            frame_us = int(a.info.get("frame_us") or 10000)
            fr, delay = frame_stats([f for f in frames if f[0] <= p0 + dur], frame_us)
            res = {"time": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t0)), "label": label, "seconds": round(dur, 1),
                   "link": {"kind": a.link.kind, "addr": a.link.addr}, "extras": bool(a.extras_on),
                   "frame_hz": round(1e6 / frame_us, 1), "frames": fr, "delay": delay,
                   "ping": {"sent": sent, "answered": len(pings),
                            "p50_ms": round(_pct(pings, 50), 1) if pings else None,
                            "p95_ms": round(_pct(pings, 95), 1) if pings else None,
                            "max_ms": round(max(pings), 1) if pings else None},
                   "throughput_kbit_s": round((rx1 - rx0) * 8 / 1000.0 / (dur + 1.2), 1),
                   "pc": {"bad_packets": bad1 - bad0, "link_drops": drops1 - drops0},
                   "board": _delta(s0, s1, ("link_drop", "link_bad", "missed"))}
            if a.link.kind == "dongle":
                col = lambda i: [r[i] for r in rssi if r[i] not in (None, 0)]
                res["radio"] = {"dongle": _delta(d0, d1, ("rx_s", "lost", "late", "rx_r", "dup", "tx_r", "retx", "fail", "usb_drop",
                                                         "rx_over", "links")),
                                "bridge": _delta(b0, b1, ("now_s", "now_r", "now_retx", "now_fail", "now_sdrop", "now_rdrop", "now_links")),
                                "rate": d1.get("rate"), "channel": d1.get("ch"), "bridge_name": d1.get("peer"),
                                "rssi_at_dongle": {"min": min(col(0)), "mean": round(statistics.fmean(col(0)), 1)} if col(0) else None,
                                "rssi_at_bridge": {"min": min(col(1)), "mean": round(statistics.fmean(col(1)), 1)} if col(1) else None}
                dg = res["radio"]["dongle"]
                tot = dg.get("rx_s", 0) + dg.get("lost", 0)
                res["radio"]["stream_loss_pct"] = round(100.0 * dg.get("lost", 0) / tot, 3) if tot > 0 else None
            elif a.link.kind == "wifi":
                col = [r[2] for r in rssi if r[2] not in (None, 0)]
                res["wifi"] = {"rssi_at_bridge": {"min": min(col), "mean": round(statistics.fmean(col), 1)} if col else None,
                               "bridge": _delta(b0, b1, ("drops", "bad"))}
            ld = getattr(a, "last_dump", None) or {}
            if ld.get("kB_s"):
                res["last_sd_fetch"] = {k: ld.get(k) for k in ("bytes", "seconds", "kB_s", "link")}
            if not a.link.connected:
                res["note"] = "the link to the PC was lost during the test"
            os.makedirs(self.folder, exist_ok=True)
            fn = time.strftime("%Y%m%d_%H%M%S", time.localtime(t0)) + (f"_{label}" if label else "") + ".json"
            with open(os.path.join(self.folder, fn), "w", encoding="utf-8") as f:
                json.dump(res, f, indent=2)
            res["file"] = fn
            self.result = res
            lost = fr.get("loss_pct")
            a.log("ok", f"link test {label or ''}: {fr['received']}/{fr['expected']} frames ({lost} % lost), "
                        f"delay p95 {delay['p95_ms'] if delay else '?'} ms, ping median {res['ping']['p50_ms']} ms -> link_tests/{fn}")
            if extras is not None and extras != was and a.link.connected and not (a.rec and not a.rec.closed):
                a.set_extras(was)
        except Exception as e:  # noqa: BLE001
            self.error = str(e)
            a.log("warn", f"link test failed: {e}")
        finally:
            self.running = False

    def snapshot(self):
        return {"running": self.running, "elapsed": round(time.time() - self.t0, 1) if self.running else None,
                "seconds": self.seconds if self.running else None, "result": self.result, "error": self.error}

    def history(self, n=30):
        out = []
        try:
            for fn in sorted(os.listdir(self.folder), reverse=True)[:n]:
                if fn.endswith(".json"):
                    with open(os.path.join(self.folder, fn), encoding="utf-8") as f:
                        out.append(dict(json.load(f), file=fn))
        except OSError:
            pass
        return out
