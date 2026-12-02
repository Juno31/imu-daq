"""Accelerometer + gyroscope in every recording, end to end on the PC side, with no hardware.

A fake board answers the server's commands with byte packets built exactly as teensy_imu_wifi.ino builds them
('T' text, 'X' extras, 'F' frame). The bytes go through link.Parser and Link._dispatch into server.App, which starts a
recording; the test then reads imu.csv / session.json / summary.json back.

    python -m unittest discover -s host/tests -v        (from imu_wireless/; standard library only)
"""
import csv
import json
import os
import shutil
import struct
import sys
import tempfile
import unittest

HOST = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HOST)

import link as linkmod  # noqa: E402
import recorder  # noqa: E402
import server  # noqa: E402

NAMES = ["T1", "T7", "T12", "L3", "L5", "S2"]
N = len(NAMES)
FRAME_US, EXTRAS_US = 10000, 20000                 # firmware 2.2: frames 100 Hz, accelerometer + gyroscope 50 Hz
INFO = ("@info fw=teensy_imu_wifi ver=2.2 frame_us=10000 report_us=10000 extras_us=20000 npods=6 "
        "pods=" + ",".join(f"{n}:{'AB'[i // 3]}{i % 3}:4A:1" for i, n in enumerate(NAMES)) +
        " sd=1 link_baud=1000000 i2c=400000 extras=0")


def x_payload(frame, acc, gyr, acc_bits, gyr_bits):
    """'X' as sendExtras(): frame u32, npods u8, acc-new bits u8, gyro-new bits u8, per IMU ax ay az (Q8) gx gy gz (Q9)"""
    p = struct.pack("<IBBB", frame, N, acc_bits, gyr_bits)
    for a, g in zip(acc, gyr):
        p += struct.pack("<3h", *[round(v * 256) for v in a]) + struct.pack("<3h", *[round(v * 512) for v in g])
    return p


def f_payload(frame, t_us, q, fresh_bits):
    """'F' as sendFrame(): frame u32, t_us u32, ok bits, fresh bits, npods, per IMU w x y z (Q14), per IMU age_us i32"""
    p = struct.pack("<IIBBB", frame, t_us, (1 << N) - 1, fresh_bits, N)
    for w in q:
        p += struct.pack("<4h", *[round(v * 16384) for v in w])
    return p + struct.pack(f"<{N}i", *[1234] * N)


def sample(frame, k):
    """Synthetic values of IMU k on a frame, exactly representable in Q8 / Q9 (no rounding on the board side)."""
    acc = [0.25 * k, -0.5, 9.75 + frame / 256.0]
    gyr = [frame / 512.0, -k / 512.0, 0.5]
    return acc, gyr


class FakeBoard:
    """Answers the server's commands the way the Teensy does, as packet bytes fed through the link parser."""

    def __init__(self, app):
        self.app, self.sent, self.extras, self.late = app, [], False, None

    def deliver(self, *packets):
        lk = self.app.link
        for t, p in lk.parser.feed(b"".join(linkmod.packet(ord(t), p) for t, p in packets)):
            lk._dispatch(t, p)

    def text(self, line):
        self.deliver(("T", line.encode()))

    def send(self, chars):
        self.sent.append(chars)
        for c in chars:
            if c in "aA":
                self.extras = c == "a"
                self.text(f"@extras {'on' if self.extras else 'off'}")
                # the firmware's @info follows, but the server may already be building the start's metadata
                self.late = INFO.replace("extras=0", f"extras={int(self.extras)}")
            elif c == "S":
                if self.late:
                    self.text(self.late)
                    self.late = None
                self.text("@rec start file=TRIAL001.CSV sd=ok")
            elif c == "E":
                self.text("@rec stop frames=6 missed=0 file=TRIAL001.CSV")
        return True

    def stream(self, frames):
        """Frames 0..frames-1 with extras at 50 Hz: a new accelerometer / gyroscope sample on even frames."""
        hold = None
        for fr in range(frames):
            pk = []
            if self.extras:
                if fr % (EXTRAS_US // FRAME_US) == 0:
                    hold = [sample(fr, k) for k in range(N)]
                    bits = (1 << N) - 1
                else:
                    bits = 0
                pk.append(("X", x_payload(fr, [a for a, _ in hold], [g for _, g in hold], bits, bits)))
            q = [[1.0, 0.0, 0.0, 0.0]] * N
            pk.append(("F", f_payload(fr, 1_000_000 + fr * FRAME_US, q, (1 << N) - 1)))
            self.deliver(*pk)


class ExtrasEndToEnd(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="imu_extras_test_")
        self._settings = server.SETTINGS_FILE
        server.SETTINGS_FILE = os.path.join(self.tmp, "settings.json")   # never read / write the real settings
        self.app = server.App(os.path.join(self.tmp, "data"))
        self.board = FakeBoard(self.app)
        self.app.link.send = self.board.send
        self.app.link.connected = True
        self.app.link.kind, self.app.link.addr = "wifi", "test:3333"
        self.board.text(INFO)

    def tearDown(self):
        server.SETTINGS_FILE = self._settings
        shutil.rmtree(self.tmp, ignore_errors=True)

    def record(self, body, frames=6):
        r = self.app.start(dict({"date": "261202", "subject": "T01", "task": "flexion", "trial": 1}, **body))
        self.board.stream(frames)
        self.app.stop()
        d = os.path.join(self.app.data_dir, r["rel"])
        with open(os.path.join(d, "imu.csv"), newline="") as f:
            rows = list(csv.reader(f))
        return d, rows[0], rows[1:]

    def test_task_trial_records_acc_gyro_by_default(self):
        """A task trial (not jigcal, no 'extras' in the request) switches extras on and writes 93 columns."""
        d, head, rows = self.record({})
        self.assertIn("a", self.board.sent, "the server did not ask the board for accelerometer + gyroscope")
        self.assertEqual(len(head), 3 + 6 * N + N + 8 * N)            # 45 quaternion columns + 48 new ones
        for n in NAMES:
            for c in ("ax", "ay", "az", "gx", "gy", "gz", "acc_new", "gyr_new"):
                self.assertIn(f"{n}_{c}", head)
        self.assertEqual(len(rows), 6)
        col = {h: i for i, h in enumerate(head)}
        for r in rows:
            fr = int(r[col["frame"]])
            src = fr - fr % 2                                        # the sample held since the last even frame
            for k, n in enumerate(NAMES):
                acc, gyr = sample(src, k)
                for c, a, g in zip("xyz", acc, gyr):                 # CSV: acc 4, gyro 5 decimals (< 1/100 LSB)
                    self.assertAlmostEqual(float(r[col[f"{n}_a{c}"]]), a, places=4)
                    self.assertAlmostEqual(float(r[col[f"{n}_g{c}"]]), g, places=5)
                self.assertEqual(int(r[col[f"{n}_acc_new"]]), int(fr % 2 == 0))
                self.assertEqual(int(r[col[f"{n}_gyr_new"]]), int(fr % 2 == 0))
        with open(os.path.join(d, "session.json")) as f:
            meta = json.load(f)
        self.assertIs(meta["extras"], True)
        self.assertEqual(meta["extras_hz"], 50.0)
        self.assertEqual(meta["board"]["extras"], "1")              # not the stale value from before the switch
        with open(os.path.join(d, "summary.json")) as f:
            summ = json.load(f)
        rates = summ["rates_hz"]["T1"]                               # 6 frames = 60 ms: quat 6, acc / gyro 3
        self.assertEqual((rates["quat"], rates["acc"], rates["gyr"]), (100.0, 50.0, 50.0))
        self.assertIn("A", self.board.sent[-1], "extras not switched off after the recording")

    def test_option_off_gives_quaternions_only(self):
        self.app.settings["record_extras"] = False
        d, head, rows = self.record({})
        self.assertEqual(len(head), 3 + 6 * N + N)                    # 45
        self.assertNotIn("a", self.board.sent)
        with open(os.path.join(d, "session.json")) as f:
            self.assertIs(json.load(f)["extras"], False)

    def test_jigcal_always_records_acc_gyro(self):
        self.app.settings["record_extras"] = False
        _, head, _ = self.record({"task": "jigcal"})
        self.assertIn("T1_ax", head)

    def test_parser_skips_corrupt_bytes(self):
        """A bad checksum before the packets loses only that packet, not the frame and extras after it."""
        got = []
        self.app.link.on_frame = lambda f: got.append(("F", f))
        self.app.link.on_extras = lambda x: got.append(("X", x))
        bad = bytearray(linkmod.packet(ord("F"), f_payload(0, 0, [[1, 0, 0, 0]] * N, 0)))
        bad[-1] ^= 0xFF
        acc, gyr = zip(*[sample(2, k) for k in range(N)])
        good = linkmod.packet(ord("X"), x_payload(2, acc, gyr, 0b101, 0b011)) + \
            linkmod.packet(ord("F"), f_payload(2, 20000, [[1, 0, 0, 0]] * N, 0))
        for t, p in self.app.link.parser.feed(bytes(bad) + good):
            self.app.link._dispatch(t, p)
        self.assertEqual([k for k, _ in got], ["X", "F"])
        x = got[0][1]
        self.assertEqual(x["frame"], 2)
        self.assertEqual(x["acc_new"], [1, 0, 1, 0, 0, 0])
        self.assertEqual(x["gyr_new"], [1, 1, 0, 0, 0, 0])
        self.assertEqual(x["acc"][3], list(sample(2, 3)[0]))           # decode is exact for Q8 values
        self.assertEqual(self.app.link.parser.bad, 1)


class RecorderOnly(unittest.TestCase):
    def test_missing_extras_packet_writes_blank_values(self):
        """An 'X' lost on the link: the frame is still written, with empty values and new bits 0."""
        tmp = tempfile.mkdtemp(prefix="imu_rec_test_")
        try:
            rec = recorder.Recording(tmp, {"date": "261202", "subject": "T01", "task": "t", "trial": 1}, NAMES, extras=True)
            rec.begin("-")
            f = linkmod.decode_frame(f_payload(0, 0, [[1, 0, 0, 0]] * N, (1 << N) - 1))
            rec.frame(f, 0, 0.0, None)
            rec.close()
            with open(os.path.join(rec.dir, "imu.csv"), newline="") as fh:
                head, row = list(csv.reader(fh))[:2]
            col = {h: i for i, h in enumerate(head)}
            self.assertEqual(row[col["T1_ax"]], "")
            self.assertEqual(row[col["T1_acc_new"]], "0")
        finally:
            shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
