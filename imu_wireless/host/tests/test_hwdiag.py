"""Hardware diagnose over USB (hwdiag.py), with no hardware: the board simulator stands in for the Teensy on USB.

  D1  a healthy board: every automatic step passes (bridge skipped on the simulator), the wiggle test without events
      passes, the verdict is "pass" and the report is saved in data/hw_diag
  D2  "imu:T7" (no IMU behind mux A channel 1): the scan fails and names T7 and its cable; the other IMUs pass
  D3  "busB" (mux B does not answer): the scan fails and names the Teensy -> mux B wires (pins 19 / 18)
  D4  wiggle test: an IMU that drops out during the window is listed with the part ("cable mux A ch1 -> T7"), the step
      fails, and a second clean run does not turn it into a pass
  D5  refused while a recording runs
  D6  power switches: the IMUs start again = pass; their reset cause is shown but not judged ("nopwr:A" still passes)
  D7  bridge wires through a second link (a fake one): both directions pass; no lines from the Teensy = TX2 fails;
      the Teensy's packet counter does not move = RX2 fails; no radio link remembered = skipped
  D8  firmware older than the sketch in this folder: warning that names the version to flash
  D9  cancel while it runs: phase "cancelled", nothing left running
  D10 bridge wires fail at first and pass after the bridge was restarted ('Z'): warning, the restart is listed; nothing
      through the dongle: the dongle is restarted ('Y') first
  D11 the board records by itself: the scan is refused, 'E' ends the recording, the scan then runs (warning item)
  D13 nothing goes on by itself: after the start only "usb" has run, and the run waits; each "run" press runs exactly
      one check (the next one, or a named one, also again); a press while a check runs is refused; a check before the
      Teensy answered on USB is refused; checks never pressed are "skip" ("not run") in the report
  D12 Teensy restart ("#!T"): the helper waits for the new "@info"; a board that does not answer the scan is restarted
      once and the scan repeated

    python -m unittest host.tests.test_hwdiag -v        (from the top folder; standard library only)
"""
import json
import os
import shutil
import socket
import sys
import tempfile
import threading
import time
import unittest

HOST = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HOST)

import hwdiag  # noqa: E402
import server  # noqa: E402
import sim_board  # noqa: E402


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def wait_for(fn, timeout=6.0):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if fn():
            return True
        time.sleep(0.02)
    return False


class Base(unittest.TestCase):
    faults = ()

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="imu_hwdiag_test_")
        self._settings = server.SETTINGS_FILE
        server.SETTINGS_FILE = os.path.join(self.tmp, "settings.json")
        port = free_port()
        self.sim = sim_board.Sim(port=port, faults=self.faults)
        threading.Thread(target=self.sim.run, daemon=True, name="sim").start()
        time.sleep(0.2)
        self.app = server.App(os.path.join(self.tmp, "data"))
        self.app.settings.update(record_extras=False, auto_fill=False, auto_rezero=False)
        self.app.connect("wifi", f"127.0.0.1:{port}", remember=False)
        self.assertTrue(wait_for(lambda: self.app.link.connected and self.app.info.get("pods") and self.app.stat.get("up_s")),
                        "no link to the simulator")
        self.d = self.app.hwdiag
        self.d.sim_link = ("wifi", f"127.0.0.1:{port}")
        self._wiggle_s = hwdiag.WIGGLE_S
        hwdiag.WIGGLE_S = 3

    def tearDown(self):
        hwdiag.WIGGLE_S = self._wiggle_s
        self.d.cancel.set()
        self.app.shutdown()
        self.sim.conn = None
        server.SETTINGS_FILE = self._settings
        shutil.rmtree(self.tmp, ignore_errors=True)

    def run_auto(self, timeout=60):
        """Press every check's button in turn, as the operator would (each waits for its press since 2026-12-11)."""
        self.d.action({"action": "start", "port": "sim"})
        self.assertTrue(wait_for(lambda: self.d.s["phase"] == "ready", 15), "the USB check did not finish")
        while self.d.s["next"] and self.d.s["next"] != "wiggle":
            self.d.action({"action": "run"})
            self.assertTrue(wait_for(lambda: self.d.s["phase"] == "ready", timeout), "a check did not finish")
        return {st["id"]: st for st in self.d.snapshot()["steps"]}

    def finish(self):
        self.d.action({"action": "finish"})
        self.assertTrue(wait_for(lambda: self.d.s["phase"] == "done"))
        return self.d.snapshot()

    def item(self, step, name):
        return next(i for i in step["items"] if i["name"] == name)


class Healthy(Base):
    def test_d1_all_pass_and_report(self):
        st = self.run_auto()
        self.assertEqual(self.d.s["phase"], "ready")
        for sid in ("usb", "firmware", "sd", "scan", "stream", "power"):
            self.assertEqual(st[sid]["status"], "pass", (sid, st[sid]))
        self.assertEqual(st["bridge"]["status"], "skip")
        self.assertEqual(len([i for i in st["scan"]["items"] if i["status"] == "pass"]), 8)      # 2 muxes + 6 IMUs
        self.assertIn("power-on reset", self.item(st["power"], "switch A")["text"])
        self.assertEqual(self.d.snapshot()["restarts"], [])
        self.d.action({"action": "wiggle"})
        self.assertEqual(self.d.s["phase"], "wiggle")
        self.assertTrue(wait_for(lambda: self.d.s["phase"] == "ready", 8))
        snap = self.finish()
        self.assertEqual(snap["verdict"], "pass", snap["steps"])
        path = os.path.join(self.app.data_dir, snap["report"])
        with open(path, encoding="utf-8") as f:
            rep = json.load(f)
        self.assertEqual(rep["verdict"], "pass")
        self.assertEqual(len(rep["steps"]), len(hwdiag.STEPS))
        self.assertEqual(rep["thresholds"]["rate_min"], hwdiag.RATE_MIN)

    def test_d4_wiggle_names_the_cable(self):
        self.run_auto()
        self.d.action({"action": "wiggle"})
        self.assertTrue(wait_for(lambda: self.d.s["phase"] == "wiggle", 2))
        time.sleep(0.3)
        self.sim.lose(1, "i2c", kept=True, down_ms=200, extra=" nomux=0 noimu=4 errs=4")
        self.assertTrue(wait_for(lambda: self.d.s["phase"] == "ready", 8))
        snap = self.d.snapshot()
        w = next(s for s in snap["steps"] if s["id"] == "wiggle")
        self.assertEqual(w["status"], "fail")
        self.assertTrue(any("cable mux A ch1 -> T7" in e["part"] for e in snap["events"]), snap["events"])
        self.assertIn("cable mux A ch1 -> T7", w["advice"])
        self.d.action({"action": "wiggle"})                       # a clean second run keeps the failure
        self.assertTrue(wait_for(lambda: self.d.s["wiggle"]["runs"] == 2 and self.d.s["phase"] == "ready", 8))
        self.assertEqual(self.d._step("wiggle")["status"], "fail")
        self.assertEqual(self.finish()["verdict"], "fail")

    def test_d13_one_check_per_press(self):
        d = self.d
        d.action({"action": "start", "port": "sim"})
        self.assertTrue(wait_for(lambda: d.s["phase"] == "ready", 15))
        time.sleep(2.0)                                           # nothing runs by itself
        st = {x["id"]: x["status"] for x in d.snapshot()["steps"]}
        self.assertEqual(st["usb"], "pass")
        self.assertEqual([k for k, v in st.items() if v != "pending"], ["usb"], st)
        self.assertEqual(d.s["next"], "firmware")
        d.action({"action": "run"})                               # the next one only
        with self.assertRaises(RuntimeError):                     # a second press while it runs
            d.action({"action": "run"})
        self.assertTrue(wait_for(lambda: d.s["phase"] == "ready", 10))
        time.sleep(1.5)
        st = {x["id"]: x["status"] for x in d.snapshot()["steps"]}
        self.assertEqual(st["firmware"], "pass")
        self.assertEqual(st["sd"], "pending")
        self.assertEqual(d.s["next"], "sd")
        d.action({"action": "run", "step": "scan"})               # a named one, out of order
        self.assertTrue(wait_for(lambda: d.s["phase"] == "ready", 15))
        self.assertEqual(d._step("scan")["status"], "pass")
        self.assertEqual(d._step("sd")["status"], "pending")
        d.action({"action": "run", "step": "firmware"})           # again
        self.assertTrue(wait_for(lambda: d.s["phase"] == "ready", 10))
        snap = self.finish()
        st = {x["id"]: x for x in snap["steps"]}
        self.assertEqual(st["sd"]["status"], "skip")
        self.assertEqual(st["sd"]["detail"], "not run")
        self.assertEqual(st["wiggle"]["status"], "skip")

    def test_d13b_checks_need_usb_first(self):
        d = self.d
        with d.lock:                                              # an open run whose USB check failed
            d.s = d._blank()
            d.s.update(phase="ready", port="COM9")
            d._step("usb")["status"] = "fail"
        with self.assertRaises(RuntimeError):
            d.action({"action": "run", "step": "scan"})

    def test_d5_refused_while_recording(self):
        self.app.start({"subject": "S1", "task": "t"})
        self.assertTrue(wait_for(lambda: self.app.rec is not None and not self.app.rec.closed))
        with self.assertRaises(RuntimeError):
            self.d.action({"action": "start", "port": "sim"})
        self.app.stop()

    def test_d7_bridge_wires(self):
        d, app = self.d, self.app

        class FakeLink:                                           # the second connection through the bridge
            teensy_tx, teensy_rx = True, True

            sent = []                                             # restarts asked for: ("bridge" | "dongle", text)
            cure = None                                           # the restart that makes both wires work

            def __init__(self, on_frame, on_text, on_bridge):
                self.on_text, self.on_bridge, self.connected, self.error = on_text, on_bridge, False, None

            def send_bridge(self, text):
                FakeLink.sent.append(("bridge", text))
                if FakeLink.cure == "bridge":
                    FakeLink.teensy_tx = FakeLink.teensy_rx = FakeLink.radio = True

            def send_dongle(self, text):
                FakeLink.sent.append(("dongle", text))
                if FakeLink.cure == "dongle":
                    FakeLink.radio = True
            radio = True

            def connect(self, kind, addr):
                self.connected = True

            def send(self, chars):                                # the probe's 'p': what comes back shows what works
                if not self.radio:
                    return
                self.on_bridge("@bridge up_s=5")
                if self.teensy_tx:
                    self.on_text("@stat frame=1")
                if self.teensy_rx:
                    fake["rx"] += 1

            def close(self):
                self.connected = False
        # on the real board only packets from the bridge count in "@pong rx="; the simulator also counts the commands
        # of the link that stands in for USB, so the counter is set here
        fake, say = {"rx": 10}, self.sim.say
        self.sim.say = lambda t: say(f"@pong rx={fake['rx']}" if t.startswith("@pong") else t)
        d.link_factory = FakeLink
        d.active = True
        with d.lock:
            d.s = d._blank()
            d.s.update(port="COM5", prev={"kind": "wifi", "addr": "192.168.0.9"})
        d._bridge()
        b = d._step("bridge")
        self.assertEqual(b["status"], "pass", b)
        FakeLink.teensy_tx = False
        d._bridge()
        self.assertEqual(self.item(d._step("bridge"), "Teensy TX2 (pin 8) -> XIAO")["status"], "fail")
        self.assertIn("pin 8", d._step("bridge")["advice"])
        FakeLink.teensy_tx, FakeLink.teensy_rx = True, False
        d._bridge()
        self.assertEqual(self.item(d._step("bridge"), "XIAO -> Teensy RX2 (pin 7)")["status"], "fail")
        # D10: both wires dead until the bridge is restarted
        FakeLink.teensy_tx = FakeLink.teensy_rx = False
        FakeLink.sent.clear()
        FakeLink.cure = "bridge"
        d._bridge()
        b = d._step("bridge")
        self.assertEqual(FakeLink.sent, [("bridge", "restart")])
        self.assertEqual(b["status"], "warn", b)
        self.assertIn("that cured it", self.item(b, "bridge restart")["text"])
        self.assertEqual(self.item(b, "XIAO -> Teensy RX2 (pin 7)")["status"], "pass")
        self.assertTrue(d.s["restarts"][-1]["cured"])
        # ... and a restart that does not help leaves the failure
        FakeLink.teensy_tx, FakeLink.teensy_rx, FakeLink.cure = True, False, None
        d._bridge()
        self.assertEqual(d._step("bridge")["status"], "fail")
        self.assertIn("no change", self.item(d._step("bridge"), "bridge restart")["text"])
        # nothing through the dongle: the dongle is restarted first
        FakeLink.teensy_tx = FakeLink.teensy_rx = True
        FakeLink.radio, FakeLink.cure = False, "dongle"
        FakeLink.sent.clear()
        d.s["prev"] = {"kind": "dongle", "addr": "COM3"}
        d._bridge()
        self.assertEqual(FakeLink.sent, [("dongle", "restart")])
        self.assertEqual(d._step("bridge")["status"], "warn")
        self.assertIn("that cured it", self.item(d._step("bridge"), "dongle restart")["text"])
        d.s["prev"] = None
        d._bridge()
        self.assertEqual(d._step("bridge")["status"], "skip")
        d.active = False

    def test_d11_board_recording_by_itself(self):
        self.app.link.send("S")
        self.assertTrue(wait_for(lambda: self.sim.recording, 3))
        self.d.active = True
        found = self.d._scan()
        sc = self.d._step("scan")
        self.assertEqual(len(found), 6, sc)
        self.assertEqual(self.item(sc, "board recording")["status"], "warn")
        self.assertEqual(sc["status"], "warn")
        self.assertFalse(self.sim.recording)
        self.d.active = False

    def test_d12_teensy_restart(self):
        d = self.d
        d.active = True
        up = float(self.app.stat.get("up_s", 0))
        time.sleep(2.2)
        self.assertTrue(d._reboot_teensy(15))
        self.assertTrue(wait_for(lambda: float(self.app.stat.get("up_s", 99)) < 2.2, 5), "the simulator did not restart")
        # a board that ignores the scan command: restarted once, the scan repeated
        cmd, deaf = self.sim.cmd, {"k": True}

        def cmd2(c):
            if c == "k" and deaf["k"]:
                return None
            return cmd(c)
        self.sim.cmd = cmd2
        reboot = d._reboot_teensy
        d._reboot_teensy = lambda *a: (deaf.update(k=False), reboot(15))[1]
        found = d._scan()
        self.assertEqual(len(found), 6)
        self.assertIn("that cured it", self.item(d._step("scan"), "Teensy restart")["text"])
        self.assertEqual(d._step("scan")["status"], "warn")
        d.active = False

    def test_d8_old_firmware(self):
        self.app.info.update(fw="teensy_imu_wifi", ver="2.5")
        self.d._firmware()
        f = self.d._step("firmware")
        if hwdiag.ver_tuple(hwdiag.repo_fw_version()) > (2, 5):
            self.assertEqual(self.item(f, "version")["status"], "warn")
            self.assertIn(hwdiag.repo_fw_version(), f["advice"])
        self.app.info.update(ver=hwdiag.repo_fw_version())
        self.d._firmware()
        self.assertEqual(self.item(self.d._step("firmware"), "version")["status"], "pass")

    def test_d9_cancel(self):
        self.d.action({"action": "start", "port": "sim"})
        self.assertTrue(wait_for(lambda: self.d.s["phase"] == "ready", 15))
        self.d.action({"action": "run", "step": "stream"})
        time.sleep(1.0)
        self.d.action({"action": "cancel"})
        self.assertTrue(wait_for(lambda: self.d.s["phase"] == "cancelled", 5))
        self.assertTrue(wait_for(lambda: not self.d.thread.is_alive(), 3))
        self.assertFalse(self.d.active)


class MissingImu(Base):
    faults = ("imu:T7",)

    def test_d2_scan_names_the_imu(self):
        st = self.run_auto()
        self.assertEqual(st["scan"]["status"], "fail")
        self.assertEqual(self.item(st["scan"], "T7")["status"], "fail")
        self.assertEqual(self.item(st["scan"], "T1")["status"], "pass")
        self.assertIn("mux A ch1 -> T7", st["scan"]["advice"])
        self.assertEqual(st["stream"]["status"], "pass")          # the five that answer stream
        self.assertNotIn("T7", [i["name"] for i in st["stream"]["items"]])
        self.assertEqual(self.finish()["verdict"], "fail")


class DeadBus(Base):
    faults = ("busB",)

    def test_d3_scan_names_the_mux_wires(self):
        st = self.run_auto()
        self.assertEqual(self.item(st["scan"], "mux B")["status"], "fail")
        self.assertEqual(self.item(st["scan"], "mux A")["status"], "pass")
        self.assertIn("pins 19 (SCL) and 18 (SDA)", st["scan"]["advice"])
        self.assertEqual(self.item(st["power"], "switch B")["status"], "skip")


class SwitchDoesNotCut(Base):
    faults = ("nopwr:A",)

    def test_d6_reset_cause_is_shown_not_judged(self):
        st = self.run_auto()
        self.assertEqual(self.item(st["power"], "switch A")["status"], "pass")
        self.assertIn("internal reset", self.item(st["power"], "switch A")["text"])
        self.assertIn("power-on reset", self.item(st["power"], "switch B")["text"])
        self.assertEqual(st["power"]["status"], "pass")


if __name__ == "__main__":
    unittest.main()
