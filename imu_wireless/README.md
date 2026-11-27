# IMU Wireless — six IMUs on a Teensy, live over WiFi

An IMU-only version of the IMU DAQ GUI: no NI-DAQ, no EMG. The Teensy 4.1 reads six BNO085 through two muxes at
120 Hz and records every frame to its SD card. A XIAO ESP32-S3 on the Teensy's Serial2 sends the frames over WiFi to
the PC, where the GUI plots them live and starts and stops the recordings.

```
 6 × BNO085 ── STEMMA QT ── Mux A (Wire1) / Mux B (Wire) ── Teensy 4.1 ── SD card (full copy of every recording)
                                                              │ Serial2, 1 Mbaud (pins 7 / 8)
                                                              ▼
                                                     XIAO ESP32-S3 ─── WiFi (TCP 3333, beacon UDP 3334)
                                                                          ▼
                                       PC: host/server.py ── browser GUI  http://127.0.0.1:8766
```

## Wiring

Pin-level drawing: [hardware/wiring.html](hardware/wiring.html) (regenerate with `python hardware/gen_wiring.py`).

| From | To | Wire |
|---|---|---|
| Teensy pins 16 / 17 (SCL1 / SDA1), 3V3, GND | Mux A (PCA9546A, 0x70) IN | STEMMA QT lead A |
| Teensy pins 19 / 18 (SCL / SDA), 3V3, GND | Mux B (PCA9546A, 0x70) IN | STEMMA QT lead B |
| Mux A ch0 / ch1 / ch2 | T1 / T7 / T12 (BNO085, 0x4A) | STEMMA QT |
| Mux B ch0 / ch1 / ch2 | L3 / L5 / S2 (BNO085, 0x4A) | STEMMA QT |
| Teensy **pin 8 (TX2)** | XIAO **D8** (RX, GPIO7) | signal |
| Teensy **pin 7 (RX2)** | XIAO **D9** (TX, GPIO8) | signal |
| Teensy **VIN** (5 V) | XIAO **5V** | power |
| Teensy **GND** | XIAO **GND** | ground |

- Power: a USB power bank into the Teensy. The XIAO takes 5 V from Teensy VIN; its own regulator makes 3.3 V.
  Do not feed it from the Teensy's 3V3 pin: WiFi transmit peaks (~350 mA) are more than that pin can give.
- Teensy and XIAO pins are both 3.3 V, so the UART needs no level shifter. **Never put 5 V on a Teensy pin** or on a
  STEMMA QT red wire.
- D8 / D9 rather than D6 / D7: D6 / D7 are the ESP32's UART0, which prints the boot log.
- Use the XIAO's external antenna (U.FL) if it came with one: the brace and the body block a lot of 2.4 GHz.

## Firmware (once per board, Arduino IDE 2)

**Teensy 4.1:** board *Teensy 4.1*, USB Type *Serial* (Teensy package tested 1.62.0). No library to install.
Upload `firmware/teensy_imu_wifi/teensy_imu_wifi.ino`.

**XIAO ESP32-S3:** Boards Manager **esp32 by Espressif** (tested 3.3.5), board *XIAO_ESP32S3*, *USB CDC On Boot: Enabled*.

1. Copy `firmware/esp32_wifi_bridge/wifi_config.example.h` to `wifi_config.h` (same folder) and enter your WiFi name and
   password. `wifi_config.h` is not committed.
2. Upload `firmware/esp32_wifi_bridge/esp32_wifi_bridge.ino`.

Without `wifi_config.h`, or when that network is not found within 15 s, the bridge makes its **own network**
`IMU-WIFI-xxxx` (password `imu12345`). Join it from the PC and connect to **192.168.4.1**. This works anywhere and
needs no router.

With arduino-cli:
```
arduino-cli compile --upload -p COM5 --fqbn teensy:avr:teensy41:usb=serial firmware/teensy_imu_wifi
arduino-cli compile --upload -p COM6 --fqbn esp32:esp32:XIAO_ESP32S3:CDCOnBoot=cdc firmware/esp32_wifi_bridge
```

## Run the GUI

Double-click **`start.bat`** (Python from the `daq` conda env or `.venv`, as for the main GUI). Use
`start.bat --sim` to try everything with the **board simulator** (no hardware needed). The simulator stands still
for 8 s, then bends for 8 s, and `--sim-drop 0.02` loses 2 % of the frames on the "WiFi". The GUI needs only the
Python standard library; pyserial is needed only for the USB connection.

| Step | What you do |
|---|---|
| **1 · Connect** | Bridges announce themselves every second and are listed; click *Connect*, or type the address (`192.168.4.1` on the bridge's own network). *Connect USB* uses the Teensy's cable instead (same protocol). Shows link, WiFi signal, firmware, SD card and each IMU (Hz, fresh %). *Restart IMUs* if one shows NO DATA. |
| **2 · Session** | test date, subject, location, protocol, team, notes → `data/<date>/<subject>/session_info.json` |
| **3 · Participant** | age, sex, height, weight (BMI), dominant side, group, pain, consent → `participant.json`. The height also scales the spine model. |
| **4 · Calibration** | the spine page: sensor placement, **still hold** (3 s, stand still) and **forward bend** (6 s, bend 40° or more). Needed for spine angles and the 3D model. |
| **5 · Record** | task and trial, **Space** = start / stop, **M** = marker, **Z** = zero the display. Live 3D board and roll / pitch / yaw per IMU, the calibrated spine, and the recordings of this subject. |
| **6 · Review** | `/review`: spine angles (T7 relative to T12), each IMU's angles, data quality (link vs SD frames), markers, 3D replay. |

If the server is not running, the browser page shows *Server offline*. Only one server runs at a time; a second
start just opens the browser.

### What a recording contains

`data/<date>/<subject>/<subject>_<task>_trialNN/`

| File | Content |
|---|---|
| `imu.csv` | every frame that arrived over the link: `frame, t_us` (Teensy clock), `pc_time_s`, per IMU `ok, fresh, w, x, y, z`, then per IMU `age_us` |
| `events.csv` | start, stop, markers, link drops: PC time, frame, Teensy time |
| `session.json` · `summary.json` | what / who / when, firmware and bridge; frames, missing frames (with ranges), length, SD file name |
| `sd_TRIALnnn.CSV` | the Teensy's SD copy (fetched over the link) |
| `imu_filled.csv` | `imu.csv` with every missing frame taken from the SD copy (`src` = `link` or `sd`) |
| `spine_cal.json`, `session_info.json`, `participant.json` | calibration and info at the time of recording |

### When the WiFi drops

- **The SD card always has every frame.** When frames go missing on the link, the GUI fetches the SD file after
  *Stop* and fills the gaps (option in step 1, on by default; or *Fetch SD* per recording). Only the newest recording's
  SD file can be fetched over the link; older ones are on the card as `TRIAL001.CSV`, …
- **A recording keeps going if the link is lost.** The GUI reconnects by itself. If *Stop* is pressed while the
  link is down, the PC files are closed and the board is told to stop as soon as the link is back.
- No SD card: recordings are saved on the PC only (the GUI warns).

## Link protocol

Packets in both directions: `A5 | type | length u16 | payload | Fletcher-16`.

| Type | Direction | Payload |
|---|---|---|
| `F` | Teensy → PC | frame u32, t_us u32, ok bits, fresh bits, IMU count, per IMU w x y z (int16, Q14), per IMU age_us (int32) |
| `T` | Teensy → PC | a text line: `#…` log, `@info`, `@stat` (every second), `@rec start/stop`, `@dump …` |
| `D` | Teensy → PC | SD file bytes: offset u32 + data (the PC confirms every 4 KB with `n`) |
| `B` | bridge → PC | `@bridge name=… mode=sta/ap ip=… rssi=…` every second |
| `C` | PC → Teensy | command letters: `i` info, `s` status, `h` header, `r` restart IMUs, `S` start, `E` end, `D` send last SD file, `n` / `x` download ack / abort |

The bridge reads the Teensy's stream packet by packet, so its own `B` packets never split one. Commands are framed,
so stray bytes (an ESP32 reset, noise) can never start or stop a recording. Over USB, plain command letters work
too (Arduino Serial Monitor), and `b` switches USB to the packets above.
