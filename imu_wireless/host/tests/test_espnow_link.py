"""ESP-NOW link protocol (firmware/esp32_wifi_bridge/espnow_link.h), compiled on the PC and run against a simulated
radio that loses packets (fw/espnow_link_check.cpp). Skipped when no g++ is installed. The sketches themselves are
not compiled here (they need the ESP32 Arduino core).

Validation criteria (set before the change):
  E1  body and dongle link within 1 s; a stream packet longer than one radio packet is refused
  E2  with 0, 5, 20 and 50 % of the radio packets lost - and with a radio that reports "delivered" for lost packets -
      the reliable byte stream arrives complete, in order and without repeats, in both directions
  E3  the receiver's count of lost stream packets equals the number really lost; received + lost = sent
  E4  an idle link stays up; after a restart of the dongle or of the body the link comes back and data flows again;
      a body that goes silent is dropped after 3 s and taken back when it returns
  E5  pairing: a dongle paired to another body does not connect; a free dongle does not take a body that has a
      dongle; a dongle paired to this body takes it over, and the replaced dongle notices
  E6  the two sketches hold identical copies of espnow_link.h and espnow_radio.h
"""
import os
import shutil
import subprocess
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
FW = os.path.join(HERE, "..", "..", "firmware")
BRIDGE, DONGLE = os.path.join(FW, "esp32_wifi_bridge"), os.path.join(FW, "esp32_espnow_dongle")


class EspNowLink(unittest.TestCase):
    def test_copies_identical(self):                                     # E6
        for fn in ("espnow_link.h", "espnow_radio.h"):
            with open(os.path.join(BRIDGE, fn), "rb") as a, open(os.path.join(DONGLE, fn), "rb") as b:
                self.assertEqual(a.read().replace(b"\r\n", b"\n"), b.read().replace(b"\r\n", b"\n"),
                                 f"{fn} differs between esp32_wifi_bridge and esp32_espnow_dongle")

    @unittest.skipUnless(shutil.which("g++"), "no g++")
    def test_protocol_on_a_lossy_radio(self):                            # E1 - E5
        tmp = tempfile.mkdtemp(prefix="enl_")
        try:
            exe = os.path.join(tmp, "check")
            subprocess.run(["g++", "-std=c++17", "-Wall", "-O1", "-I", BRIDGE, "-o", exe,
                            os.path.join(HERE, "fw", "espnow_link_check.cpp")], check=True, capture_output=True, text=True)
            r = subprocess.run([exe], capture_output=True, text=True, timeout=120)
            self.assertEqual(r.returncode, 0, r.stdout)
            self.assertIn("all passed", r.stdout)
        finally:
            shutil.rmtree(tmp, ignore_errors=True)


if __name__ == "__main__":
    unittest.main()
