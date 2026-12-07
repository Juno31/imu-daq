"""Firmware 2.6: the automatic bus-level resets (serviceAutoReset() in firmware/teensy_imu_wifi/teensy_imu_wifi.ino),
cut out of the sketch and compiled on the PC against stand-ins (fw/auto_reset_check.cpp). A bus recovery first and
repeatedly, a mux reset only for a mux that does not answer, a power cycle only when the bus stays stuck or no IMU has
a heading left to lose. Skipped when no g++ is installed."""
import os
import shutil
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
INO = os.path.join(HERE, "..", "..", "firmware", "teensy_imu_wifi", "teensy_imu_wifi.ino")


def excerpt():
    s = open(INO, encoding="utf-8").read()
    a, b = s.index("// automatic resets per bus"), s.index("void resetSay(")
    c, d = s.index("// once a second: a bus with none of its IMUs running"), s.index("void rebootTeensy(")
    return s[a:b] + "\n" + s[c:d]


@unittest.skipUnless(shutil.which("g++"), "no g++")
class FwAutoReset(unittest.TestCase):
    def test_bus_level_resets(self):
        tmp = tempfile.mkdtemp(prefix="fwauto_")
        try:
            with open(os.path.join(tmp, "auto_reset_excerpt.h"), "w", encoding="utf-8") as f:
                f.write(excerpt())
            exe = os.path.join(tmp, "check")
            c = subprocess.run(["g++", "-std=c++17", "-Wall", "-I", tmp, "-o", exe, os.path.join(HERE, "fw", "auto_reset_check.cpp")],
                               capture_output=True, text=True)
            self.assertEqual(c.returncode, 0, c.stderr)
            r = subprocess.run([exe], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stdout)
            self.assertIn("all passed", r.stdout)
            self.assertNotIn("FAIL", r.stdout)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
