"""SD fetch over the link: any older recording by number (firmware 2.3 "#Fnnn"), the 'D' fallback for older firmware,
and a wrong or missing file. End to end against the board simulator (sim_board.py) over a real TCP link.

    python -m unittest discover -s host/tests -v        (from imu_wireless/; standard library only)

Validation criteria (set before the change):
  V1  firmware 2.3: an older trial (not the board's last file) is fetched by number; the saved sd_TRIALnnn.CSV is
      byte-identical to the file on the (simulated) card; the host sends "#Fnnn", never 'D'
  V2  firmware 2.3: the newest trial and a middle one are fetched the same way
  V3  old firmware (no fetch=1 in @info): the host falls back to 'D'; the newest trial is fetched; an older one fails
      with a message that names the fix (flash 2.3) and saves nothing; the next fetch works
  V4  a file that is not on the card: clear error, nothing saved, the next fetch works
  V5  a bad sd_file name in summary.json: refused before anything is sent to the board
  V6  the name check stays as a safety net: a board that sends another file is aborted, nothing saved
  V7  old firmware ignores "#F001" without side effects (no download, no recording, still answers commands)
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

import server  # noqa: E402
import sim_board  # noqa: E402


def free_port():
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def wait_for(cond, timeout=10.0):
    t = time.time() + timeout
    while time.time() < t:
        if cond():
            return True
        time.sleep(0.05)
    return False


class SdFetch(unittest.TestCase):
    faults = ()

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="imu_sdfetch_test_")
        self._settings = server.SETTINGS_FILE
        server.SETTINGS_FILE = os.path.join(self.tmp, "settings.json")
        port = free_port()
        self.sim = sim_board.Sim(port=port, faults=self.faults)
        threading.Thread(target=self.sim.run, daemon=True, name="sim").start()
        time.sleep(0.2)
        self.app = server.App(os.path.join(self.tmp, "data"))
        self.app.settings.update(record_extras=False, auto_fill=False)
        self.sent = []
        orig = self.app.link.send

        def spy(chars):
            self.sent.append(chars)
            return orig(chars)
        self.app.link.send = spy
        self.app.connect("wifi", f"127.0.0.1:{port}", remember=False)
        self.assertTrue(wait_for(lambda: self.app.link.connected and self.app.info.get("pods")), "no link to the simulator")

    def tearDown(self):
        self.app.shutdown()
        self.sim.conn = None
        server.SETTINGS_FILE = self._settings
        shutil.rmtree(self.tmp, ignore_errors=True)

    def record(self, trial):
        r = self.app.start({"date": "261204", "subject": "F01", "task": "flexion", "trial": trial,
                            "video": False, "emg": False})
        time.sleep(0.4)
        self.app.stop()
        return r["rel"], r["sd_file"]

    def fetch(self, rel):
        self.app.last_dump = None
        self.sent.clear()
        self.app.fetch_sd(rel)
        self.assertTrue(wait_for(lambda: (self.app.last_dump or {}).get("ok") is not None, 15), "fetch did not finish")
        return self.app.last_dump

    def sd_copy(self, rel, name):
        p = os.path.join(self.app.data_dir, rel, f"sd_{name}")
        if not os.path.isfile(p):
            return None
        with open(p, "rb") as f:
            return f.read()

    def set_sd_file(self, rel, name):
        p = os.path.join(self.app.data_dir, rel, "summary.json")
        with open(p) as f:
            s = json.load(f)
        s["sd_file"] = name
        with open(p, "w") as f:
            json.dump(s, f)


class NewFirmware(SdFetch):
    def test_v1_v2_older_middle_newest(self):
        self.assertEqual(self.app.info.get("fetch"), "1")
        recs = [self.record(n) for n in (1, 2, 3)]
        self.assertEqual([f for _, f in recs], ["TRIAL001.CSV", "TRIAL002.CSV", "TRIAL003.CSV"])
        for rel, name in (recs[0], recs[1], recs[2]):           # oldest first: the board's last file is TRIAL003
            d = self.fetch(rel)
            self.assertTrue(d["ok"], d)
            self.assertEqual(self.sent[0], f"#F{name[5:8]}")
            self.assertNotIn("D", self.sent)
            self.assertEqual(self.sd_copy(rel, name), bytes(self.sim.files[name]), f"{name} differs from the card")
            self.assertIn("fill", d)

    def test_v4_missing_file(self):
        rel, _ = self.record(1)
        self.set_sd_file(rel, "TRIAL050.CSV")
        d = self.fetch(rel)
        self.assertFalse(d["ok"])
        self.assertIn("not on the board's SD card", d["error"])
        self.assertIsNone(self.sd_copy(rel, "TRIAL050.CSV"))
        self.assertIsNone(self.app.dump)
        self.set_sd_file(rel, "TRIAL001.CSV")                   # the next fetch works
        self.assertTrue(self.fetch(rel)["ok"])

    def test_v5_bad_name(self):
        rel, _ = self.record(1)
        for bad in ("-", "FOO.CSV", "TRIAL1.CSV", "../TRIAL001.CSV"):
            self.set_sd_file(rel, bad)
            self.sent.clear()
            with self.assertRaises(RuntimeError):
                self.app.fetch_sd(rel)
            self.assertEqual(self.sent, [])
            self.assertIsNone(self.app.dump)

    def test_v6_safety_net(self):
        recs = [self.record(n) for n in (1, 2)]
        self.sim.dump_start = lambda name, real=self.sim.dump_start: real(self.sim.last_trial)   # a faulty board
        d = self.fetch(recs[0][0])
        self.assertFalse(d["ok"])
        self.assertIn("the board sent TRIAL002.CSV, not TRIAL001.CSV", d["error"])
        self.assertIn("x", self.sent)
        self.assertIsNone(self.sd_copy(recs[0][0], "TRIAL001.CSV"))
        self.assertIsNone(self.sd_copy(recs[0][0], "TRIAL002.CSV"))


class OldFirmware(SdFetch):
    faults = ("oldfw",)

    def test_v3_fallback(self):
        self.assertNotEqual(self.app.info.get("fetch"), "1")
        recs = [self.record(n) for n in (1, 2)]
        d = self.fetch(recs[0][0])                              # older: the old firmware can only send TRIAL002
        self.assertEqual(self.sent[0], "D")
        self.assertFalse(d["ok"])
        self.assertIn("the board's last file is TRIAL002.CSV, not TRIAL001.CSV", d["error"])
        self.assertIn("flash teensy_imu_wifi 2.3", d["error"])
        self.assertIsNone(self.sd_copy(recs[0][0], "TRIAL001.CSV"))
        self.assertIsNone(self.app.dump)
        d = self.fetch(recs[1][0])                              # newest: works as before
        self.assertTrue(d["ok"], d)
        self.assertEqual(self.sent[0], "D")
        self.assertEqual(self.sd_copy(recs[1][0], "TRIAL002.CSV"), bytes(self.sim.files["TRIAL002.CSV"]))

    def test_v7_old_parser_ignores_hash_f(self):
        self.record(1)
        texts = []
        orig = self.app.link.on_text
        self.app.link.on_text = lambda t: (texts.append(t), orig(t))
        self.app.link.send("#F001")
        self.app.link.send("p")
        self.assertTrue(wait_for(lambda: any(t.startswith("@pong") for t in texts), 5), "board stopped answering")
        self.assertFalse(any(t.startswith("@dump") for t in texts), texts)
        self.assertIsNone(self.sim.dump)
        self.assertFalse(self.sim.recording)


if __name__ == "__main__":
    unittest.main()
