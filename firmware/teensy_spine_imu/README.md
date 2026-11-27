# teensy_spine_imu: the second set's firmware (six IMUs, based on the senior's brace firmware)

This is a copy of `SID_Lab_handover/teensy_spine_imu/teensy_spine_imu.ino` (handover of 2026-11-25), changed for the
second set: Adafruit BNO085 IMUs on Adafruit PCA9546A muxes.

| Bus | Mux (0x70) | ch0 | ch1 | ch2 | ch3 |
|---|---|---|---|---|---|
| Wire1 (pins 16 SCL1 / 17 SDA1) | Mux A | T1 | T7 | T12 | free |
| Wire (pins 19 SCL / 18 SDA) | Mux B | L3 | L5 | S2 | free |

Changes from the original:
- **Six pods** (the original has 8: C7 T3 T6 T9 / T11 L1 L3 S1). The DAQ data packet on P0.0 is therefore
  86 bytes instead of 110 (`12 + 12 x pods + 2`); the host finds the pod count from the packets.
- **0x4A fallback**: each pod is looked for at 0x4B (SparkFun BNO086) and then at 0x4A (Adafruit BNO085 default).
- **Soft reset** of a pod that does not start streaming on the first try (Adafruit BNO085 after power-up).
- Every per-pod start-up line names the mux, channel and address, e.g. `# T1: OK (mux A ch0, addr 0x4A, report every 7 ms)`.

Everything else (120 Hz, SYNC, SD, USB commands) is the same as the original. The GUI in `host/` reads the pod names
from the board and switches its layout (spine view, connections view, review) between the senior's 8-IMU brace and
this 6-IMU set by itself.

Board: Teensy 4.1, USB Type: Serial. SdFat comes with Teensyduino.

```
arduino-cli compile --fqbn teensy:avr:teensy41:usb=serial firmware/teensy_spine_imu
arduino-cli upload  --fqbn teensy:avr:teensy41:usb=serial -p <teensy port> firmware/teensy_spine_imu
```
