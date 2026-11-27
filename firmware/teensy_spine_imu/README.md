# teensy_spine_imu (senior's brace firmware, with the 0x4A fallback added)

This is a copy of `SID_Lab_handover/teensy_spine_imu/teensy_spine_imu.ino` (handover of 2026-11-25) with one change.
At start-up, each pod is looked for at **0x4B** (SparkFun BNO086, the senior's brace) and then at **0x4A**
(Adafruit BNO085 default). The pod then uses the address it answered at.
The boot line shows which address was found: `# C7: OK (mux A ch0, addr 0x4A, report every 7 ms)`.

This lets the second set run unchanged: Adafruit BNO085 IMUs with Adafruit PCA9546A muxes (0x70, ch0–3, the same
channel command as the original mux). Everything else (8 pods, 120 Hz, SYNC, P0.0 packets, SD, USB commands) is the
same as the original, so the GUI in `host/` needs no change.

Board: Teensy 4.1, USB Type: Serial. SdFat comes with Teensyduino.

```
arduino-cli compile --fqbn teensy:avr:teensy41:usb=serial firmware/teensy_spine_imu
arduino-cli upload  --fqbn teensy:avr:teensy41:usb=serial -p <teensy port> firmware/teensy_spine_imu
```
