"""Firmware 2.5: the magnetometer comparison of the IMU driver (firmware/teensy_imu_wifi/bno085.cpp) compiled on the PC against a simulated
I2C bus (fw/bno085_mag_check.cpp, fw/arduino_stub). With "#V" on, the rotation vector (with magnetometer) and
the magnetic field are asked for and read next to the game rotation vector, without resetting the IMU.
Skipped when no g++ is installed."""
import os
import shutil
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.join(HERE, "..", "..", "firmware", "teensy_imu_wifi")


@unittest.skipUnless(shutil.which("g++"), "no g++")
class FwBno085Mag(unittest.TestCase):
    def test_state_machine(self):
        tmp = tempfile.mkdtemp(prefix="fwmag_")
        try:
            exe = os.path.join(tmp, "check")
            c = subprocess.run(["g++", "-std=c++17", "-Wall", "-I", os.path.join(HERE, "fw", "arduino_stub"), "-I", FW, "-o", exe,
                                os.path.join(HERE, "fw", "bno085_mag_check.cpp"), os.path.join(FW, "bno085.cpp")],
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
