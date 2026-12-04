"""V8: the firmware's '#Fnnn' parser (teensy_imu_wifi.ino resetParse / fetchTrial), compiled on the PC with stubs.
Skipped when no g++ is installed. The rest of the firmware is not compiled here (it needs Teensyduino)."""
import os
import shutil
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
INO = os.path.join(HERE, "..", "..", "firmware", "teensy_imu_wifi", "teensy_imu_wifi.ino")


@unittest.skipUnless(shutil.which("g++"), "no g++")
class FwFetchParse(unittest.TestCase):
    def test_parser(self):
        with open(INO, encoding="utf-8") as f:
            src = f.read()
        a = src.index("// #Fnnn: send TRIALnnn.CSV")
        b = src.index("void handleCmd(")
        tmp = tempfile.mkdtemp(prefix="fwparse_")
        try:
            with open(os.path.join(tmp, "fw_region.inc"), "w", encoding="utf-8") as f:
                f.write(src[a:b])
            shutil.copy(os.path.join(HERE, "fw", "fetch_parse_check.cpp"), tmp)
            exe = os.path.join(tmp, "check")
            subprocess.run(["g++", "-std=c++17", "-Wall", "-o", exe, os.path.join(tmp, "fetch_parse_check.cpp")],
                           check=True, capture_output=True, text=True)
            r = subprocess.run([exe], capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stdout)
            self.assertIn("all passed", r.stdout)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
