# IMU Wireless — six spine IMUs on a Teensy, live over a radio link, with Delsys EMG and GoPro video

The wireless system of this repository ([overview](../README.md)), without the NI DAQ of the wired one. The Teensy 4.1
reads six Adafruit BNO085 (T1 T7 T12 L3 L5 S2) through two Adafruit PCA9546A muxes at 100 Hz and records every frame to
its SD card. A XIAO ESP32-S3 on the Teensy's Serial2 sends the frames to the PC over WiFi, or over ESP-NOW to a USB
dongle. The GUI on the PC plots them live, starts and stops the recordings, and with each trial it can also record
**Delsys Trigno EMG** (Trigno SDK) and **GoPro video** (USB), all from the same Start / Stop.

**Contents:** [Wiring](#wiring) · [Firmware](#firmware-once-per-board-arduino-ide-2) ([hardware reset](#hardware-reset),
[after an IMU restart](#after-an-imu-restart-heading-check), [USB dongle](#usb-dongle-esp-now), [I2C budget](#i2c-budget-six-imus)) ·
[Run the GUI](#run-the-gui) ([connection check](#connection-check-step-1), [spine view](#spine-view),
[what a recording contains](#what-a-recording-contains), [Settings](#settings--in-the-top-bar-key-s),
[magnetometer comparison](#magnetometer-comparison-firmware-25), [GoPro](#gopro-cameras-usb), [Delsys EMG](#delsys-emg-trigno-sdk),
[when the WiFi drops](#when-the-wifi-drops)) · [Tools](#command-line-tools) · [Link protocol](#link-protocol)

```
 6 × BNO085 ── STEMMA QT ── Mux A (Wire1) / Mux B (Wire) ── Teensy 4.1 ── SD card (full copy of every recording)
                                                              │ Serial2, 1 Mbaud (pins 7 / 8)
                                                              ▼
                                                     XIAO ESP32-S3 ─── WiFi (TCP 3333, beacon UDP 3334)
                                                                          ▼
                                       PC: host/server.py ── browser GUI  http://127.0.0.1:8766

 or, without the PC's WiFi:          XIAO ESP32-S3 ─── ESP-NOW ─── XIAO ESP32-C3 dongle ── USB ── PC
```

The bridge offers both links at the same time: WiFi as before, and ESP-NOW to a **USB dongle** on the PC
(see [USB dongle](#usb-dongle-esp-now)). With the dongle the PC's own WiFi stays free, e.g. for the internet.

## Wiring

Pin-level drawing: [hardware/wiring.html](hardware/wiring.html) (regenerate with `python hardware/gen_wiring.py`).

| From | To | Wire |
|---|---|---|
| Teensy pins 16 / 17 (SCL1 / SDA1), 3V3, GND | Mux A (PCA9546A, 0x70) IN | STEMMA QT lead A |
| Teensy pins 19 / 18 (SCL / SDA), 3V3, GND | Mux B (PCA9546A, 0x70) IN | STEMMA QT lead B |
| Mux A ch0 / ch1 / ch2 | T1 / T7 / T12 (BNO085, 0x4A) | STEMMA QT |
| Mux B ch0 / ch1 / ch2 | L3 / L5 / S2 (BNO085, 0x4A) | STEMMA QT |
| Teensy **pin 8 (TX2)** | XIAO **D7** (RX, GPIO44) | signal |
| Teensy **pin 7 (RX2)** | XIAO **D6** (TX, GPIO43) | signal |
| Teensy **VIN** (5 V) | XIAO **5V** | power |
| Teensy **GND** | XIAO **GND** | ground |

- Power: a USB power bank into the Teensy. The XIAO takes 5 V from Teensy VIN; its own regulator makes 3.3 V.
  Do not feed it from the Teensy's 3V3 pin: WiFi transmit peaks (~350 mA) are more than that pin can give.
- Teensy and XIAO pins are both 3.3 V, so the UART needs no level shifter. **Never put 5 V on a Teensy pin** or on a
  STEMMA QT red wire.
- D6 / D7 are also the ESP32's UART0: at power-up it prints its boot log on D6. The Teensy ignores it, because it
  takes commands only as packets with a checksum.
- Use the XIAO's external antenna (U.FL) if it came with one: the brace and the body block a lot of 2.4 GHz.

## Firmware (once per board, Arduino IDE 2)

**Teensy 4.1:** board *Teensy 4.1*, USB Type *Serial* (Teensy package tested 1.62.0). No library to install.
Upload `firmware/teensy_imu_wifi/teensy_imu_wifi.ino` (version 2.7, written for the Adafruit PCA9546A + BNO085).
The GUI shows the version the board runs (Settings → IMU recording); features marked *firmware 2.x* below need at
least that version on the board.

How the Teensy firmware runs the IMUs (`bno085.cpp`, `pca9546a.h`):
- **One state machine per IMU:** switch the mux channel (the mux register is read back to check it switched), find
  the BNO085 at 0x4A (or 0x4B), reset it, read its start-up messages, ask for the game rotation vector every 9 ms,
  wait for the first one, then poll it when the next one is due.
- **Short steps, alternating buses:** one short I2C transaction per step, alternating Wire1 (bus A) and Wire
  (bus B). A missing, unplugged or stuck IMU never holds up the others.
- **Automatic recovery:** a failed IMU is tried again every second. One that stops reporting for 0.3 s, or resets
  itself, is set up again. Each change is reported to the GUI (`@pod … state=ok / nomux / noimu / nostart / lost`).
- **A lost IMU is not reset unless it has to be (firmware 2.4):** the game rotation vector's heading is set when the
  BNO085 starts, so every reset costs the heading. An IMU lost through I2C errors (10 failed transfers in a row, e.g. a
  cable contact that opens for a few ms) is first looked for again *without* a reset. If its reports come by
  themselves it never restarted (a restarted BNO085 sends nothing until it gets Set Feature) and it carries on with
  the same heading: `@pod … state=lost why=i2c`, then `state=ok kept=1 reset=none down_ms=…`. If none come, Set Feature
  is sent again (`kept=0 reset=unknown`: it may have restarted unseen), and only then is it reset as before
  (`reset=host`). `why=selfreset` / `reset=self` = the chip sent its own start-up message. `why=silent` = it answered
  but sent no report for 0.3 s. The GUI counts these per IMU (step 1, **IMU restarts**) and appends every event to
  `data/imu_restart_log.csv` (and to a running recording's `events.csv`); only `kept=0` counts as a restart for the
  calibration. The Teensy's own starts are logged with the cause (`@info srsr=`, the i.MX RT1060 `SRC_SRSR` register).
  Checked on the PC against a simulated bus: `host/tests/test_fw_bno085_resume.py`.
- **Fault logging (firmware 2.7, reports only):** to find *where* a fault is, not just that it happened.
  - Come-back lines carry `nomux=N noimu=N errs=N`: looks at which the mux did not answer (Teensy → mux cable / its
    power, or the mux), looks at which the mux answered but the IMU did not (mux → IMU cable, or the IMU without
    power), I2C errors while it was down.
  - After every start that cost the heading the firmware asks the BNO085 why it started (SH-2 Product ID Request
    `0xF9` → Response `0xF8`, byte 1; SH-2 Reference Manual 1000-3625 v1.2, 6.3.1 / 6.3.2): `@imuid T7 cause=1` =
    **power-on reset** (its 3.3 V dropped out), 2 internal (the reset command), 3 watchdog, 4 RST pin, 5 other.
  - Optional supply monitor: one wire from mux A's 3.3 V pad to pin 14 (A0), mux B's to pin 15 (A1). Measured every
    loop *relative to the Teensy's own 3.3 V* (the ADC reference), so it shows the drop over that bus's cable and
    contacts. `@stat … vmin=A:3291,B:-` (lowest mV per second, `-` = no wire) and `@vdip bus=A min_mv=… ms=…` for
    every dip below 90 % (dips shorter than one loop pass can be missed). Without the wires nothing changes.
  - The GUI server adds to `data/imu_restart_log.csv`: `incident` (rows within 3 s), `nomux`, `noimu`,
    `i2c_errs_down`, `imu_reset_cause`, `vmin_a_mv` / `vmin_b_mv`, `dip_min_mv` / `dip_ms`, `teensy_up_s` (so a
    Teensy start can be placed at its real time), `radio_rssi`, and `cal_phase` (`jig->still` = jig alignment
    saved and no still hold since, `calibrated`, `recording`). Radio link lost / back rows timestamp a body-module
    power loss. A log with the old columns is kept as `imu_restart_log_until_<time>.csv`.
  - `python tools/restart_report.py [--day 2026-12-08] [--list] [--csv out.csv]` groups the rows into incidents and
    names each one: `teensy_power`, `bus_power` (2+ IMUs of a bus restarted by themselves = their shared power / GND
    path), `imu_power`, `mux_unreachable`, `imu_unreachable`, `data_contact` (heading kept: SDA / SCL), `supply_dip`,
    with counts per calibration phase and per IMU.
- **I2C clock test:** `#S1` / `#S2` / `#S4` (GUI: *I2C clock while streaming* in the IMU restarts card) set the
  streaming clock to 100 / 200 / 400 kHz until the next power-up. A test for the wiring, not a setting to record
  with: at 100 kHz the six IMUs no longer fit the 10 ms frame (see *I2C budget*).
- **I2C speeds:** start-up traffic at 100 kHz (safe on longer cables), streaming at 400 kHz. Teensy's `Wire`
  allows the BNO085's long clock stretching.
- **Rate:** frames at 100 Hz, a native BNO085 rate (set `FRAME_PERIOD_US 8333` for 120 Hz).
- **Accelerometer + gyroscope (extras):** while the PC switches them on (every recording by default, always for jig
  trials) at `EXTRAS_US` = 20000 µs, **50 Hz**. At the quaternion rate (firmware 2.1) the quaternions of six IMUs fell
  to ~64 Hz: each I2C transfer blocks the loop, so both buses share one budget of ~10 ms per frame. See *I2C budget* below.
- **Reset wires** (see *Hardware reset* below; STEMMA QT alone still works): each BNO085 RST pad, each mux RST pad
  and a power switch per bus. Set `IMU_RST` / `MUX_RST` / `BUS_PWR` at the top of the sketch (−1 = not wired).
  `IMU_INT` (optional) lets the Teensy read an IMU only when it has data.

**Bench check:** in the Arduino Serial Monitor (115200), type `k`. Each mux reports what answers on each channel:
```
@scan bus=A mux=ok ch0=4A ch1=4A ch2=4A ch3=-
@scan bus=B mux=ok ch0=4A ch1=4A ch2=4A ch3=-
```
`mux=none` = that mux is not reached (lead wires, SDA/SCL swapped, power). `chN=-` = no IMU on that channel (cable).
`switch-failed` = the mux does not take the channel. `s` prints each IMU's state, resets and I2C errors.

If an IMU still drops out:
- Use short STEMMA QT cables (≤ 20 cm) on the IMU side. Every Adafruit board adds its own 10 kΩ pull-ups,
  which is fine, but long cables slow the edges at 400 kHz.
- Keep the BNO085 DI pad open (0x4A) and the mux A0–A2 open (0x70).
- Power everything from the Teensy's 3V3, never 5 V on the STEMMA QT red wire.
- Wire the IMU's RST pad if `s` shows it reaching `nostart` again and again.

### Hardware reset

From the GUI (step 1, card **Hardware reset**, and a button on each problem in the connection check), from least to
most drastic. Wiring: second drawing in `hardware/wiring.html`.

| Reset | Command | Wires | What it clears |
|---|---|---|---|
| I2C bus recovery | `#Ra` / `#Rb` | none | A chip left in the middle of a byte (e.g. the Teensy reset during a read) holds SDA low, so no START is possible. Up to 9 SCL clocks (8 bits + ACK) free it, then a START + STOP with SCL high (resets every chip's I2C state). Open-drain only; stops as soon as SDA is free. Also runs at every power-up when SDA or SCL is found low (result in `@info` as `boot_bus=A:-,B:6+`: - idle, N clocks then free +, still stuck !). |
| IMU reset | `#L0`…`#L5`, `#La` | BNO085 RST → pins 2 3 4 (T1 T7 T12), 5 6 9 (L3 L5 S2) | A hung BNO085, even one that no longer answers on I2C. Without the wire: soft reset over SHTP. |
| Mux reset | `#Ma` / `#Mb` | mux RST → pin 20 (A), 21 (B) | The mux's own I2C state; all channels off. |
| Bus power cycle | `#Pa` / `#Pb` | P-MOSFET gate → pin 22 (A), 23 (B) | Everything on the bus: 3.3 V off for 0.3 s (SDA, SCL and the RST wires are held low meanwhile so nothing back-powers the boards), then the IMUs start again. |
| Teensy reboot | `#T` | none | The Teensy (closes an open SD recording first). |
| Bridge restart | `Z` packet `restart` | none | The XIAO. The link reconnects by itself (~5 s). |

- **Automatic** (`#A1` / `#A0`, the *Automatic* box), firmware 2.6: the gentlest step first, and a reset only for
  the part that shows the fault, because every IMU reset costs its heading.
  - One IMU that stops answering is looked for without a reset for 30 s (an open SDA / SCL contact looks like this
    and the chip runs on behind it); only then is it reset. While its mux does not answer it is never reset. One that
    answers but is silent gets Set Feature three times first.
  - A bus with none of its IMUs running gets a bus recovery after 2 s and then every 5 s (it resets no chip, so also
    while recording). The mux is reset only when the mux itself does not answer (after 5, 20 and 60 s). A power cycle
    comes only after 60 s, and only when the bus is still stuck low or none of its IMUs has a heading left to lose;
    while un-reset IMUs are still waiting, not before 5 min. At most three, then the bus is left alone until one of
    its IMUs runs again. Mux resets and power cycles not while recording.
  - After a Teensy restart, IMUs that are still running are taken over without a reset (`kept=1 … boot=1`): same
    heading. The GUI then does not count that IMU as restarted.
- **Test:** `#J0`…`#J5` (an IMU) or `#Ja` / `#Jb` (a mux) leaves that chip stuck in the middle of a read, holding SDA
  low, exactly as a Teensy reset during a read does; the bus stays down until a recovery (`#R`, automatic or at boot).
  Refused while recording. Tested on the hardware: every IMU and both muxes, 3 times each, all freed (3-8 clocks).
- **While recording** (or sending an SD file) the firmware refuses a reset unless forced (`#!Pa`); the GUI asks first.
- Every reset is answered with `@reset what=… target=… event=… by=user|auto|boot`, listed in the card and the event log.
- A reset restarts the IMU's game rotation vector (a new heading; tilt stays referenced to gravity). What the GUI
  does about it: [After an IMU restart](#after-an-imu-restart-heading-check).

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
arduino-cli compile --upload -p COM6 --fqbn esp32:esp32:XIAO_ESP32S3:USBMode=hwcdc,CDCOnBoot=default firmware/esp32_wifi_bridge
```

### After an IMU restart (heading check)

The game rotation vector has no magnetometer, so its heading is set when the BNO085 starts. An IMU that restarts after
the calibration has a new heading; its tilt is still right. The GUI repairs this from a short still stand, without the
jig (`host/spinecal.py`, `server.py` *heading check*, `tests/test_rezero.py`):

- **Heading bar:** when an IMU restarted since the calibration, a bar at the top of every page names it. *Start*, then
  the participant stands still and upright; the bar fills while every IMU is still, and after **3 s** the restarted
  IMUs get new heading offsets and a tone sounds. The still stand starts 2 s after the restart at the earliest, and
  when nobody stood still within 20 s of *Start* it asks for *Start* again. With *Settings → Start the 3 s still stand
  by itself after an IMU restart* (off by default) no *Start* press is needed, except while a trial records.
- **Posture gate:** the stand is used when every IMU is within **15°** of its still-hold tilt and the IMUs that did
  not restart agree within **3°** in heading. Outside that the bar says which IMU and angle block it; *Use this
  posture* applies it anyway, with a warning. Both limits are lab thresholds without a literature source: a tilt
  about one horizontal axis leaves the heading exact, a tilt about two axes costs at most 1.0° of heading at 15°
  (test H1 in `tests/test_rezero.py`).
- **What is kept:** the jig alignment, the still hold and the forward bend. A trial that was running when the IMU
  restarted keeps the old offset before the restart and gets `align_after_restart` in its `spine_cal.json`; Review
  uses the new offset from that moment on.
- **Every IMU restarted:** there is no IMU left as the heading reference. Each IMU's heading is then set so the stand
  matches its own still hold. The participant is taken as facing the way they faced in the still hold; a real turn
  becomes one heading shared by all IMUs, which cancels in the joint angles.
- **Restart between the jig alignment and the still hold:** that IMU's jig alignment is lost. The still hold then
  sets its heading from the standing posture (its yaw equal to the other IMUs' yaw; less exact, and a housing twisted
  about the vertical goes into the heading degree for degree). For the exact alignment capture the jig alignment
  again.
- **Assumption and limit:** the twist between the restarted IMU and the others is the same as in the still hold; a
  difference goes into the heading degree for degree. The calibration must have a jig alignment.
- The bar's × closes it with one click; it comes back when another IMU restarts more than 15 s later
  (`static/headingbar.js`). An IMU that only lost contact and kept running (`kept=1`, firmware 2.4) needs none of
  this. Not yet checked on hardware: the standing-posture heading against a valid jig alignment.

### USB dongle (ESP-NOW)

A second XIAO (ESP32-C3) on a USB port of the PC talks to the bridge over ESP-NOW, Espressif's direct radio protocol
on the 2.4 GHz WiFi channels. Neither board joins a network, and the PC's WiFi is not involved.

1. Bridge: upload `firmware/esp32_wifi_bridge` **1.2** to the XIAO ESP32-S3 (same sketch as for WiFi; nothing to set).
   Leave `wifi_config.h` out, so the bridge makes its own network on `AP_CHANNEL` (6) and the radio stays on that
   channel. (With `wifi_config.h` it follows the router's channel, and loses the dongle while it looks for the router.)
2. Dongle: board *XIAO_ESP32C3*, *USB CDC On Boot: Enabled* (the default), upload `firmware/esp32_espnow_dongle`:
   ```
   arduino-cli compile --upload -p COM7 --fqbn esp32:esp32:XIAO_ESP32C3 firmware/esp32_espnow_dongle
   ```
   No wiring: only the USB-C cable. Fit the antennas on both XIAOs.
3. GUI, step 1 *Connect & check* → **USB dongle (ESP-NOW)**: pick the dongle's COM port, *Connect dongle*. The dongle
   looks through channels 1–13, finds the bridge and connects by itself; the bridges it hears are listed with their
   signal. *Pair* ties the dongle to one bridge (kept in the dongle; needed only when several body modules are on);
   *Any bridge* removes the pairing. The GUI reconnects to the dongle at the next start (*Reconnect at start*).

What is different from WiFi:

- **Frames** (`F`, `X`) are sent once and numbered. A lost radio packet is a missing frame on the PC, counted by the
  dongle (*frame packets lost*, also in `summary.json` → `radio`) and filled from the SD file after *Stop* as before.
  An `X` packet travels in the same radio packet as its frame.
- **Everything else** (text, SD file chunks, status, and the PC's commands) is repeated until the other side
  acknowledges it and arrives complete and in order, so *Start* / *Stop* and *Fetch SD* work as over TCP.
  ESP-NOW itself does not guarantee delivery to the application
  ([Espressif](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/network/esp_now.html)); this
  is done in `espnow_link.h` (protocol at the top of that file), which both sketches share.
- **Radio rate**: 1 Mbps by default (ESP-NOW's default, longest range). Espressif measured about 214 kbit/s in open air
  at this rate ([ESP-FAQ](https://docs.espressif.com/projects/esp-faq/en/latest/application-solution/esp-now.html));
  100 Hz frames with accelerometer + gyroscope need about 142 kbit/s, so the margin is small and *Fetch SD* is slower
  than over WiFi. A faster rate (*Radio rate* in the GUI, kept in the dongle, used by both ends) shortens every packet
  on the air at the cost of range. Which rate suits the lab is what the link test is for.
- Not encrypted and not authenticated, like the TCP port: any dongle in range can connect to a bridge.
- If the radio link drops, the dongle stays connected to the PC, the GUI shows *No radio*, the board keeps recording
  to SD, and the dongle reconnects by itself.

**Link test** (same card, any link): *Test link* measures for 15–120 s and saves `data/link_tests/<time>_<label>.json`:

| Value | Meaning |
|---|---|
| frames received / expected, % lost, longest gap | from the board's own frame numbers |
| delay p50 / p95 / max | how much later than the fastest frames a frame arrives (PC arrival time − board frame time, clock offset and drift removed). Jitter and queueing; not the fixed part of the delay |
| ping median / p95 | round trip of a command (`p` → `@pong`), 4 per second; half of it bounds the one-way command delay |
| radio | dongle and bridge counters over the test: frame packets lost, repeats, packets the radio did not acknowledge, signal at both ends |
| kbit/s | what arrived at the PC |

*Fetch SD* reports its speed in the event log (`… kB/s`), and the next link test result includes the last one.

#### Bench test before relying on the dongle

None of the numbers above are measured on this hardware yet. Suggested checks, each one a 30 s link test with
*acc + gyro* ticked (the recording stream), label as given, and the same with the WiFi link for comparison:

| # | Setup | Label | Accept when |
|---|---|---|---|
| 1 | module on the bench, 1 m from the dongle | `bench_1m` | 0 % frames lost, no repeats to speak of: the baseline |
| 2 | module worn, participant facing the PC, 2 m | `worn_front_2m` | frames lost < 1 %, longest gap ≤ 50 ms |
| 3 | worn, back to the PC (body and brace between the antennas), 2 m | `worn_back_2m` | as 2 |
| 4 | worn, moving through the tasks (bending, turning) | `worn_moving` | as 2; note the longest gap |
| 5 | worn at the far end of the working area (e.g. 5 m) | `worn_5m` | frames lost < 2 % |
| 6 | 2–5 again at another radio rate (e.g. 6 or 12 Mbps) | `…_6M` | keep the rate with the lowest loss at the far end |
| 7 | a 60 s recording with acc + gyro, then *Fetch SD* | — | fetch completes; note kB/s; `imu_filled.csv` has 0 frames still missing |
| 8 | 10 × Start / Stop while worn | — | every one confirmed; no "did not confirm" in the log |
| 9 | walk out of range during a recording and come back | — | GUI shows *No radio*, then recovers; the SD file is complete |

The accept values are a starting point, not a standard: the SD copy makes every recording complete regardless, so
they only decide how good the live view is and how often the (slow) SD fetch is needed. For GoPro / EMG timing the
ping and delay rows show how far the "frame that had arrived" in `events.csv` can lag; the tap tools give the offset
itself and do not depend on the link.

### I2C budget (six IMUs)

Teensy `Wire` / `Wire1` transfers block the loop, so bus A and bus B do **not** run in parallel: all six IMUs share one
budget of 10 ms per 100 Hz frame. Estimate at 400 kHz (9 clocks = 22.5 µs per byte, address byte included), SHTP
packet = 4 B header + 5 B timestamp + reports (game rotation vector 12 B, accelerometer 10 B, gyroscope 10 B; the
lengths in `reportLen()`). Each packet read = mux select (~50 µs) + header read (5 B, ~115 µs) + packet read. Clock
stretching by the BNO085 is not included (not measured), so these are lower bounds.

| Per 10 ms, 6 IMUs | quaternion only | + acc/gyro 100 Hz (fw 2.1) | + acc/gyro 50 Hz (fw 2.2) |
|---|---|---|---|
| reports in one packet (41 B) | 3.9 ms (39 %) | 6.6 ms (66 %) | 5.3 ms (53 %) |
| reports in separate packets (21 / 19 / 19 B) | 3.9 ms (39 %) | 11.3 ms (113 %) | 7.6 ms (76 %) |

Measured (2026-12-02, six IMUs, `summary.json` / `imu.csv`): quaternion only 92–100 new quaternions/s per IMU; with
acc/gyro at 100 Hz 63–64/s for quaternion, accelerometer and gyroscope alike, i.e. the bus was saturated. Empty
polls (header reads that find nothing) use the remaining time; firmware 2.2 no longer polls every 600 µs after an
accelerometer / gyroscope packet but waits until the next quaternion is due. Serial2 to the bridge: 'F' 89 B + 'X'
85 B per frame = 17.4 kB/s, 17 % of 1 Mbaud (unchanged at 50 Hz, 'X' is sent with every frame). Check each new
recording's `rates_hz`: quaternions should stay at the quaternion-only level, accelerometer / gyroscope ≈ 50.
If they do not, the next steps are the INT wires (`IMU_INT`, no empty polls) or non-blocking I2C so both buses
transfer at once.

## Run the GUI

Double-click **`start.bat`** (Python from the `daq` conda env or `.venv`, as for the main GUI). Use
`start.bat --sim` to try everything with the **board simulator** (no hardware needed; `--sim-jig` puts its IMUs in a jig that rests on its 6 faces during a six-face recording). The simulator stands still
for 8 s, then bends for 8 s, and `--sim-drop 0.02` loses 2 % of the frames on the "WiFi". The GUI needs only the
Python standard library; pyserial is needed only for the USB connection.

The pages follow the IMU DAQ GUI's layout: the step strip in the top bar, one page per step, and on Task recording the
spine panel (left, wide screens), the live IMU cards, Saved recordings (right) and the transport bar at the bottom.

| Step | What you do |
|---|---|
| **1 · Connect & check** | Bridges announce themselves every second and are listed; click *Connect*, or type the address (`192.168.4.1` on the bridge's own network). *Connect USB* uses the Teensy's cable instead (same protocol). The [connection check](#connection-check-step-1) shows every wire live. Recording options and GoPro cameras: *Settings*. |
| **2 · Session & participant** | One page, one form, one **Save**: test date, subject ID, name, group, age, sex, height, weight and notes → one record `data/<date>/<subject>/session_record.json` (and a row in `participants.xlsx`; BMI is calculated on saving). The height scales the spine model. Older records with more fields (times, location, team, health items) stay readable, and those fields are kept when such a record is saved again. |
| **3 · Calibration** | **Per participant, in two groups.** **IMU** (with the live IMU signals): **a · jig alignment** (all IMUs in the jig, same orientation: tilt and heading against a reference IMU → `jig_alignment.json`), then on the body **b · still hold** (key `C`: records 5 / 10 / 20 s, stops by itself, saved as `<subject>_calstill_trialNN`) and **c · forward bend** (key `B` to start and stop, saved as `<subject>_calbend_trialNN`) → the spine calibration saved with every trial (`spine_cal.json`). There is no separate Static task any more; earlier recordings can be picked under *Use an earlier recording*. The IMU calibration recordings (a–c and the heading re-zero) are IMU only: they never start the Trigno base, so an EMG problem cannot warn during or block them. **EMG** (with the live EMG signals): **d · EMG offset**, a 5 / 10 / 20 s resting baseline (relaxed, still), saved under `mvc_rvc/<subject>_rest_repNN` → `rest_mV` per sensor in `normalization.json`. |
| **4 · Task recording** | Live signals first: slim status and trial header, all IMUs and the EMG traces below. task (from `tasks.json`) and trial, **Space** = start / stop, **M** = marker, **Z** = zero the display. The step counts as done once every task has 3 saved trials for this date and participant (or a task's own `"trials"` in `tasks.json`); each task button's tooltip shows the count. |
| **5 · MVC / RVC** | **After the task trials. EMG only (Delsys), no IMU board.** Pick a test from the editable protocol (default, lab protocol: in this order: RVC obliques, RVC erector spinae + multifidus, MVC obliques right, MVC obliques left, MVC erector spinae + multifidus; 3 reps each), the live EMG is the main view (live view starts on entering, ready / contract phases shaded on the traces); *Start rep* (**Space**) begins the EMG recording and *Stop rep* (**Space**) ends it: nothing starts or stops by itself, and all sensors' traces fit on one screen. The whole recording counts as the contraction (for an RVC, start once the hold is steady and stop before release). A rest timer follows as a guide. Per rep and sensor: MVC = peak RMS in a moving 0.5 s window inside the hold, RVC = RMS over the recording without its first and last 0.5 s. References: MVC = the largest over all MVC tests, RVC = mean of the reps (untick a rep to leave it out) → `data/<date>/<subject>/mvc_rvc/normalization.json / .csv`, written into every task trial of the participant with EMG after each rep (`emg_normalization.json`). Method and sources: *Method and sources* on the page, `host/mvc.py`. |
| **6 · Data review** | `/review`, the IMU DAQ GUI's Review page: each IMU's angles (and acc / gyro), events, 3D replay with the **key spine angles** at the cursor (6-IMU set: flexion / lateral bend / axial rotation of upper thorax T1–T7, lower thorax T7–T12, upper lumbar T12–L3 and lower lumbar L3–L5, each upper sensor relative to the lower one and 0 in the still hold; **kyphosis** T1–T12 and **lordosis** T12–S2 as the sagittal angle between the two sensors' surfaces, standing curvature included when the calibration has a jig alignment, otherwise shown as Δ from the still hold; *Angles CSV* saves every frame), the GoPro video in step with the cursor (and *Fetch video* for a video still on the camera), the EMG-only recordings too (EMG offset, MVC and RVC reps from `mvc_rvc/`, tagged *EMG only*), and for trials with EMG the **EMG** card (raw envelope / 100 ms RMS / % of the MVC reference, time from `emg_sync_tap.json` or the PC clock). |

**Six-face sensor calibration (hidden from the GUI since 2026-12-04):** its result (`jig_calibration.json`) is not
applied to the recordings by the GUI (only by the command-line tool `host/sensor_correction.py`, accelerometer /
gyroscope only), so the step is hidden. The page is still in `index.html` (`data-view="sensorcal"`, add it back to
`VIEWS` in `app.js` and `STEPS` in `flownav.js`). What it did:

**Six-face jig calibration, per board**, before or apart from a session. Boards in the jig, all facing the same way, warm up 10–15 min (the page shows how long the board has been on). *Record six-face trial*, hold each of the 6 faces still ≥ 15 s (a live table ticks off each face), *Stop*: the analysis runs by itself and gives each IMU's accelerometer bias, scale and axis alignment and gyroscope bias (`jig_calibration.json`). The board streams accelerometer + gyroscope (50 Hz) during this recording.

If the server is not running, the browser page shows *Server offline*. Only one server runs at a time; a second
start just opens the browser.

Tests (no hardware, standard library only): `python -m unittest discover -s host/tests -v` from `imu_wireless/`.
They feed packets built as the firmware builds them through the link parser into the server and check `imu.csv`.

### Connection check (step 1)

A live drawing of the body module (`static/connections.js`): Teensy, bridge, both muxes and every IMU with its wires,
each part OK or with the fault found (`@scan` / `@pod` lines of the firmware), a *Check first* list, and a reset
button on each problem. Cards on the same page: **Hardware reset**, **IMU restarts** (per IMU: restarts, heading kept
or lost, I2C errors; the log is `data/imu_restart_log.csv`) and the **USB dongle**.

**Exclude an IMU:** click an IMU (or its problem card), then *Exclude*; *Include* brings it back (saved in
`settings.json` → `excluded_imus`). An excluded IMU is drawn dimmed, is not counted (`IMU 5 / 5 OK · 1 excluded`),
raises no warning, is not in the live views, the spine view or the heading check, and has no columns in `imu.csv`
(`session.json` → `excluded_imus`). The Teensy still writes it to the SD file. Not while a recording runs; a
recording with every IMU excluded is refused. A Delsys sensor slot that is paired on the base but not used is excluded in Settings → Delsys EMG (*Exclude* / *Include* in the sensor list).

**IMU cards** (Task recording, Calibration): the 3D board and roll / pitch / yaw show the jig-aligned orientation
(`conj(offset) · q`) once a jig alignment exists, so boards that sit parallel read the same; the header says which
frame is shown. Display only, the recorded quaternions are unchanged.

### Hardware diagnose (Teensy on USB)

*Hardware diagnose* (Connection check card, step 1) opens a popup that leads through a bench check of the body
module with the Teensy plugged into the lab PC, so no radio is between the PC and the board (`host/hwdiag.py`,
`static/hwdiag.js`). It was added on 2026-12-11 after the contact fault on bus A (see *Open hardware questions* in
`CLAUDE.md`) took several manual swaps to locate. The popup has five pages: prepare (module and IMUs on the table),
move the USB cable from the power bank to the PC (each with a schematic drawing), the checks, the wiggle test, and
the result. Nothing runs or moves on by itself (the operator's request, 2026-12-11): *Open the port* connects and runs
only the USB check; every other check runs when its own *Run* button or the footer's *Run next check* is pressed, and
then waits; a check can be run again; the page changes only on a button press. Checks that were never run are
"skipped (not run)" in the report.

| Check | What is done | Pass |
|---|---|---|
| Teensy on USB | the port is opened and `@info` awaited for 10 s | the firmware answers |
| Firmware and start-up | version against `FW_VERSION` of the sketch in this folder, `srsr`, `boot_bus` | not older than the sketch; not started by the watchdog; both buses idle at power-up |
| SD card | `@stat sd=`, `free_mb` (no file is written) | card found, at least 500 MB free |
| Muxes and IMUs | `k` (scan): every mux at 0x70, every channel of the pod list | each mux answers, a BNO085 at 0x4A / 0x4B behind each channel in use, nothing on the others |
| Data rate and I2C errors | 5 s of `@stat` after the IMUs started again | each IMU at least 90 % of the frame rate; no I2C error, no missed frame tick |
| Bus power switches | `#Pa`, `#Pb` where `@info bus_pwr` has them | the IMUs of the bus start again within 25 s (their reset cause, `@imuid`, is shown but not judged) |
| Serial wires to the XIAO | a second connection over the radio link used last (WiFi or dongle) while USB stays connected | the Teensy's lines arrive through the bridge (TX2, pin 8); a command sent through the bridge raises `@pong rx=` (RX2, pin 7) |
| Cable wiggle test | 30 s (repeatable) in which the operator bends every cable; every `@pod` loss, I2C error, `@vdip`, Teensy restart and USB drop is listed as it happens | no event |

A failed check names the part to look at: "mux does not answer" points to the Teensy → mux lead and the Teensy
pins of that bus, "nothing behind channel n" to that IMU's cable, and in the wiggle test the firmware's `nomux` /
`noimu` counts (firmware 2.7) say whether the mux or the IMU stopped answering. The numbers 90 %, 5 s, 500 MB and
30 s are lab choices without a literature source. The result is saved as `data/hw_diag/hwdiag_<time>.json`, and
*Reconnect* on the last page goes back to the WiFi or dongle link once the cable is back on the power bank.

**Restarts:** where a restart can cure what a check found, the diagnose does it itself, once, and repeats the check:
the Teensy (`#!T`) when it is silent on USB, does not answer the scan or not every IMU starts after it; the bridge
(`Z` restart) when its serial wires pass no data; the dongle (`Y` restart) when nothing arrives through it. A board
that records by itself is first told to end (`E`). A check that passed only after a restart is a warning, and the
restart is listed with it and in the report (`restarts`). A bridge that is not reached over WiFi cannot be restarted
from the PC; the popup then says to unplug the USB cable for a few seconds.

Limits: the power-switch check shows that the firmware cycled the bus and the IMUs came back, not that the supply
really dropped: on 2026-12-11 the lab board's IMUs reported "internal reset" after the whole module had lost its
5 V, because the firmware sends each IMU a reset command at start, so the reset cause cannot confirm a power cut.
The scan and the power-switch test restart the IMUs (new headings: do the spine calibration again), so the
diagnose is refused while a recording, an SD fetch or a link test runs. The IMU and mux reset wires are only
reported as set in the firmware, not tested. With the simulator (`--sim`) the simulator stands in for the USB port
and the bridge check is skipped; `--sim-fault flaky:T7` gives the wiggle test something to find, `nopwr:A` a power
switch that does not cut. **Checked on the simulator and in a browser only (2026-12-11). Not tested on the real
board:** the USB run on the Teensy (also how the COM port comes back after the Teensy restart), the bridge check
over the dongle, and the bridge and dongle restarts.

### Spine view

The 3D spine model (Task recording panel, the Spine page, and the *Spine model* card in Data review) is posed from
the calibrated IMUs. *IMU trails* draws each sensor's path in its own colour (live: the last 400 poses; Review: the
3 s before the cursor, at most 120 poses). *Global axes* shows the X / Y / Z triad of the frame the model moves in: fixed at the
calibration, vertical = gravity, left-right = the forward-bend axis. The letters are the sensors' own axes in the
still hold, snapped to the nearest anatomical direction. The frame does not follow the body, and its heading comes
from the jig alignment, not from north.

### What a recording contains

`data/<date>/<subject>/<subject>_<task>_trialNN/`

| File | Content |
|---|---|
| `imu.csv` | every frame that arrived over the link: `frame, t_us` (Teensy clock), `pc_time_s`, per IMU `ok, fresh, w, x, y, z`, then per IMU `age_us`; with accelerometer + gyroscope on (option *Record accelerometer + gyroscope in every trial*, default on) then per IMU `ax, ay, az` (m/s², with gravity), `gx, gy, gz` (rad/s), `acc_new, gyr_new` (1 = a new 50 Hz sample on this frame; other frames repeat the last one) |
| `events.csv` | start, stop, markers, link drops: PC time, frame, Teensy time; `beep_start` / `beep_stop` = when the start / stop tone began on the PC's speakers |
| `session.json` · `summary.json` | what / who / when, firmware and bridge, `extras` / `extras_hz`; frames, missing frames (with ranges), length, SD file name, `rates_hz` (new quaternion / accelerometer / gyroscope samples per second, per IMU) |
| `sd_TRIALnnn.CSV` | the Teensy's SD copy (fetched over the link) |
| `imu_filled.csv` | `imu.csv` with every missing frame taken from the SD copy (`src` = `link` or `sd`) |
| `spine_cal.json`, `session_record.json` | calibration and the session + participant information at the time of recording. `session_record.json` = `{"session": {...}, "participant": {...}}`, one record saved by step 2 in the subject folder and copied into every trial. Folders from before 2026-12-04 have `session_info.json` and `participant.json` instead; the GUI reads both forms (`recorder.read_record`). |
| `spine_kinematics.csv` · `spine_kinematics.json` | written by itself when a task recording stops (`host/spine_export.py`; not for the calibration recordings), one row per frame of `imu_filled.csv` (or `imu.csv`): **sensor-to-sensor orientations** of adjacent IMUs (`rel_<up>_<lo>_qw..qz` = conj(q<sub>lo</sub>)·q<sub>up</sub> of the jig-aligned quaternions: the upper sensor in the lower sensor's frame, identity when parallel as in the jig), the **joint rotations** since the still hold in the body frame (`<joint>_<up>_<lo>_qw..qz`) and their **joint angles** (`…_flex_deg`, `…_lat_deg`, `…_axial_deg`: intrinsic X-Y-Z, + = forward / left / left, 0 in the still hold), `kyphosis_deg`, `lordosis_deg` (`…_delta_deg` without a jig alignment). Same maths and calibration as the Review page (jig offsets, and the new offset from the restart on for an IMU that restarted mid-trial); cells are empty where an IMU of the pair was not running. The `.json` lists every column with its unit, sign and frame, and the calibration used. Rewritten when the gaps are filled from the SD copy or a heading re-zero changes the trial's `spine_cal.json`; made on first opening in Data review for older recordings, or `python host/spine_export.py <trial folder>`. `tests/test_spine_export.py` checks it against the page's JavaScript. |
| `video/` | with GoPros on: `<trial>_cam1.mp4` (`_cam1_ch01.mp4`, … for long videos split into chapters on the card), and `video.json`: each camera's model, serial, video settings, PC times of the start request / answer / first "encoding" state and of the stop, and the files (copied, or still on the card with their SD path). `sync_tap.json` from `tools/gopro_sync.py`, `sync.json` = offsets set by hand in Review |
| `<emg>.csv` · `<emg>_aux.csv` · `<emg>_timing.csv` · `emg.json` | with Delsys EMG on (`<emg>` = the file name set in Settings, default `emg`): EMG of the active sensors, or all 16 slots (`sample, t_s`, `<name>_emg`, 2000 Hz), the 9 AUX channels of each sensor active at Start (`<name>_aux1..9`, 148.148 Hz; optional), the PC arrival time of every data block (optional), and `emg.json` (always this name): base, sensors, rates, sample counts, START / STOP times, the sync window and `files` (the names used). `emg_sync_tap.json` from `tools/emg_sync.py` |
| `imu_corrected.csv` · `imu_corrected.json` | optional, from `python host/sensor_correction.py <recording>`: every source column unchanged plus per IMU `ax_c … gz_c` (accelerometer / gyroscope corrected with the newest valid six-face jig calibration); the JSON names the calibration file (path, SHA-256) and the parameters used. The accelerometer is corrected only where a leave-one-face-out check shows the correction helps; the quaternions are not corrected. |

### Settings (⚙ in the top bar, key `S`)

A drawer on the right, as in the IMU DAQ GUI:

- **GoPro cameras:** *Record video*, *Download after stop*, *Require all cameras* (refuse to start when a camera does
  not start), *Connect* / *Disconnect*, the cameras found (battery, SD card, recording, copy progress) and their video
  settings (resolution, frame rate, lens, HyperSmooth: same on all cameras, applied again whenever a camera connects).
- **Delsys EMG:** *Record EMG*, *Require EMG*, the Trigno SDK host, *Connect* / *Disconnect*, the paired sensors (give
  each slot a name, e.g. `ESL`, to name its columns), live EMG / AUX rates, base serial and firmware. **Files:** the
  file name (fields `{trial}` = trial folder name, `{subject}`, `{task}`, `{date}`, `{trialno}`; e.g. `{trial}_emg` →
  `sub01_walking_trial01_emg.csv`; letters, digits, `_ - .` only; the next trial's names are previewed), EMG columns
  (active sensors, or all 16 slots; all 16 are kept anyway when an active sensor has several EMG channels), *Save AUX*
  (needed for the tap sync check) and *Save timing log*.
- **IMU recording:** *Record IMU* (on by default). **Off** is for sessions without the IMU set: trials record EMG
  and / or video only. The board is then not connected (turning it off closes the link, turning it on opens it again),
  nothing of it is checked or shown, the IMU calibration (3a to 3c) is skipped, and Task recording starts without a
  board as long as *Record EMG* or *Record video* is on. Such a trial has no `imu.csv`; `session.json` and
  `summary.json` say `"imu_recording": false`, and its duration is the time between start and stop on the PC clock.
  In Review its time axis is the PC clock from the first EMG sample (without EMG: from the trial's start), and it is
  tagged *no IMU*. Also: record accelerometer + gyroscope in every trial, fill missing frames from the SD copy, reconnect
  to the last board at start; frame and accelerometer rates, firmware, IMUs streaming; *Restart IMUs*. The IMU rates
  themselves are firmware constants (`FRAME_PERIOD_US`, `EXTRAS_US`).
  *Beep when a recording starts and stops* (on by default; *Test* plays both tones): the PC's speakers sound a high
  tone (1320 Hz, 0.35 s) once a recording runs and a low tone (440 Hz) as soon as Stop is pressed, for task trials,
  the calibration recordings and jig recordings, also with *Record IMU* off. One open GUI page plays it (a browser
  lets a page make sound only after a click or key press in it) and reports when the tone began; `events.csv` gets a
  `beep_start` / `beep_stop` row at that PC time with the IMU frame / Teensy time that had arrived by then. The start
  tone begins about 0.1 s after the recording started (inside the IMU data and the video); the stop tone about 0.1 s
  after Stop, when the IMUs have usually stopped already. The time includes the browser's estimate of the audio
  output delay, which has not been checked against a microphone: for frame-accurate video sync keep using the tap.
  MVC / RVC trials have their own cue beeps on that page.

### Magnetometer comparison (firmware 2.5)

*Settings → IMU recording → Magnetometer comparison* (Off / 10 / 50 / 100 Hz). The orientation the GUI records and
uses is the BNO085 **game rotation vector** (accelerometer + gyroscope): no magnetometer, so its heading starts
wherever the IMU started and is lost by a restart. With the comparison on, each BNO085 *also* sends its **rotation
vector** (the same fusion with the magnetometer: heading against magnetic north, the same after every restart) and its
calibrated magnetic field. Nothing else changes: `imu.csv`, the spine model, the calibrations and every angle keep
using the game rotation vector. This is for finding out, in the room where you measure, whether the magnetometer
heading is good enough to use: steel and electronics bend the field indoors, by a different amount at every sensor.

- Board: `#V0` off, `#V1` / `#V5` / `#V9` = 10 / 50 / 100 Hz (`@info … mag_us=`; off at power-up, the GUI switches it
  on again). `@stat` gains `mhz=` (rotation vector rate per IMU), `racc=` / `macc=` (rotation vector / magnetometer
  accuracy, 0 unreliable … 3 high). The SD file gains per IMU `mw mx my mz rv_err bx by bz rv_acc mag_acc rv_new mag_new`.
  Every extra report costs I2C time (see *I2C budget*): start with 10 Hz and check that *Frames* stays at 100 Hz.
- Trial folder: `mag.csv` (one row per frame with a new sample, joined to `imu.csv` by `frame`) and
  `mag_compare.json` (`host/mag_compare.py`, also `python mag_compare.py <trial folder>`).
- IMU cards: magnetometer accuracy, field strength, and Δ = heading of the rotation vector minus the game rotation
  vector's. Review: a *Magnetometer comparison* card.
- What is compared: both quaternions agree on "up", so `q_rv = Rz(δ) · q_game`. δ of one IMU is constant while neither
  is wrong. For a pair of neighbours, `δ_upper − δ_lower` (minus its start value) is the disagreement of the two methods
  about the pair's relative heading. *Return* (first vs last second, per method) is that method's own error when the
  posture is the same at both ends; with the sensors fixed in the jig and carried through the measuring space, any
  change of the sensor-to-sensor orientation (`rel_max`) is error.
- Over the USB dongle the bridge sends the `M` packets on its reliable channel (they can arrive after their frame; the
  PC matches by frame number). The SD copy holds every sample; the comparison reads it when it was fetched.

### GoPro cameras (USB)

`host/gopro.py` is the IMU DAQ GUI's module (`host/gopro.py` at the repository root), USB only here. HERO9 Black and
newer (Open GoPro; written for the HERO13 Black; used with three cameras on 2026-12-07, when a start refused with HTTP 500 led to the retry in `gopro.py`; tested against the simulator `host/sim_gopro.py`). On each camera: *Preferences → Connections → USB Connection → GoPro
Connect*, and *Auto Power Down → Never*: over USB a camera cannot be switched on or woken up. Each camera on USB-C is
its own network adapter; the camera is at `172.2X.1YZ.51:8080` (X Y Z = last three digits of its serial number) and is
found from the PC's own address on that network, no setup. Press *Connect* in Settings once per session.

- **Start:** the cameras are switched to video, then started; the GUI waits until each one reports *encoding*
  (Open GoPro status 10), at most 3 s, and only then starts the IMUs. **Stop:** IMUs first, then the cameras. So the
  video always covers the whole IMU recording. Six-face jig trials and the calibration trials (still hold, bend) have
  no video.
- **Timing:** `events.csv` gets `gopro_start_sent`, `gopro_start_ack`, `gopro_start_encoding`, `gopro_stop_sent`,
  `gopro_stop_ack` per camera (text = camera, ms after the request), at the PC time of each step, with the board time
  `t_us` of the newest IMU frame that had arrived by then. Use `t_us` (or `pc_time_s`) to place them on the IMU time axis;
  the `frame` of the start rows is the live stream's numbering, which restarts at 0 with the recording.
- **What the timestamps can and cannot do:** the first video frame lies between the start request and the first
  *encoding* state (~0.3 s apart on the simulator; measure your camera with `tools/gopro_sync.py --summary data`).
  GoPro does not publish where in that window recording begins, and the camera clock (file times) has 1 s steps.
  For frame-accurate alignment tap one IMU sharply where the camera sees it, right after Start, and run
  `python tools/gopro_sync.py <trial folder> --imu L5 --video-tap <s>`: it finds the tap in that IMU's accelerometer
  (±10 ms at 50 Hz) and writes `video/sync_tap.json` with the offset (video time + offset = IMU time) and how far the
  timestamps alone were from it.
- **Failures:** no camera, a camera that does not answer (3 s) or does not start recording: the trial is recorded
  without video, with a warning and a `gopro_start_error` event, unless *Require all cameras* is on (then it does not
  start). A camera unplugged during a trial: `gopro_stop_error`, the IMU recording is unaffected. A copy that breaks
  leaves no half file; the video stays on the SD card.
- **Video left on the card:** with *Download after stop* off (or after a failed copy) `video.json` notes each
  camera's files on the SD card (`"state": "on card"`). The Review list then shows *Fetch video from GoPro*, and the
  Review video card a *Fetch video* button: connect the camera (Settings → GoPro cameras → Connect) and press it. The
  camera is recognised by its serial number; the files by the SD paths noted at Stop or, for trials without them, by
  the file creation time closest to the start request (within 30 s; the camera clock may report PC local time or UTC,
  both are tried). Chapters of a long video are copied together.
- **Review video player** (`/review`, card *Video*): every camera of the trial side by side in one row, each in step with the IMU cursor (play, pause,
  step, speed, drag). Each camera has its own offset; the controls act on the camera picked in *Offset of* or clicked. The offset (IMU time at video time 0, in s) comes from, in
  this order: `video/sync.json` (set by hand here: *−1 frame* / *+1 frame* / type it, *Save offset*; *Reset* removes
  it), `video/sync_tap.json` (`tools/gopro_sync.py`), else the middle of the timestamp window. A HERO12 / HERO13
  records HEVC (H.265) only. The player never gives the browser a HEVC file (a browser plays it only through a
  hardware decoder in its graphics process, the part that fails first); it plays an **H.264 copy**
  (`host/video_h264.py`): `video/h264/<same name>.mp4`, picture only, the same frames and frame times as the camera's
  file (at most 1080 lines, a key frame every 0.5 s), made by ffmpeg at low priority right after every download
  (`settings.json` `"video_h264": false`: only when the trial is opened). A trial without a copy gets one when it is
  opened; the tile shows the progress. The camera's file stays untouched (use it for analysis and
  `tools/gopro_sync.py`). ffmpeg: `IMU_FFMPEG`, an `ffmpeg` on the PATH, or the Python package `imageio-ffmpeg` (in
  `requirements.txt`; installed with pip on first use when missing, which needs internet once).
- **Without a camera:** `start.bat --sim --sim-gopro 2` adds two simulated cameras (`host/sim_gopro.py`);
  `--sim-gopro-mp4 FILE` makes them record a real MP4 (to try the player).

### Delsys EMG (Trigno SDK)

`host/delsys.py` records Delsys Trigno EMG itself through the **Trigno SDK**: the Trigno Control Utility's TCP server
(Delsys: "a license-free server which delivers digital samples over a TCP/IP connection",
[delsys.com/support/trigno-sdk](https://delsys.com/support/trigno-sdk/); protocol from the *Trigno SDK User's Guide*
MAN-025-3-5). EMGworks is not used and cannot be started from here: Delsys documents no remote control for it (its only
external start / stop is the hardware Trigger Module). Used with the lab's Trigno Control Utility 3.5.9 (rates and command timing below were measured on the lab PC, 2026-12-04) and tested against the simulator `host/sim_delsys.py`.

- **Setup:** close EMGworks (the guide does not say whether both can use the base at once), start the Trigno Control
  Utility (installed with EMGworks, or standalone from the SDK page), pair the sensors there, then Settings → Delsys EMG
  → *Record EMG* and *Connect*. The SDK host is `127.0.0.1` when the base is on this PC.
- **Rates:** on Connect the GUI sets `ENDIAN LITTLE`, `BACKWARDS COMPATIBILITY ON`, `UPSAMPLE ON` (the guide's fixed
  2000 Hz EMG / 148.148 Hz AUX on the data ports). `MAX SAMPLES EMG? / FRAME INTERVAL?` gives the sensors' native
  rate instead (1925.9 Hz for the lab's sensor; 0 with none paired), so it is saved only as `rates.native`. Checked on
  the lab PC (TCU 3.5.9, 2026-12-04): the ports delivered 2000.0 / 148.15 samples per second of PC clock. AUX 1–3 of
  that sensor are its accelerometer (|a| ≈ 1 g at rest). Data: port 50043 = 16 EMG channels, 50044 = 16 × 9 AUX channels, float32 (guide 6.1). Which AUX
  channels hold the accelerometer depends on the sensor model and mode (guide section 7).
- **Start:** after the GoPros, before the IMUs: `START`, then the GUI waits for the first EMG data (≤ 3 s) and only
  then starts the IMUs. **Stop:** IMUs first, then, 0.3 s later, `STOP` (the real Trigno Control Utility stops the stream the moment STOP arrives); data still on the way is kept (until 0.3 s without any). START and STOP each take 1.5–2.9 s to be answered on TCU 3.5.9, so Start and Stop take that much longer. So
  the EMG covers the whole IMU recording. Six-face jig trials have no EMG.
- **Timing:** `events.csv` gets `emg_start_sent`, `emg_start_ack`, `emg_start_first_data`, `emg_stop_sent`,
  `emg_stop_ack` with the PC time and the board time `t_us` of the newest IMU frame by then.
- **What the timestamps can and cannot do:** EMG sample 0 was taken after `START` was sent and no later than the
  arrival time of any data block minus the samples before it (a sample cannot arrive before it is taken). `emg.json`
  `sync.emg_t0_window` is that window (PC time) and `emg_t0_window_ms` its width; the Stop summary shows it too.
  On TCU 3.5.9 the window is 2.6–2.7 s wide, because `START` is answered only ~2.6 s after it is sent, and the
  latest possible sample-0 time is 33–57 ms after that answer. So the timestamps alone do not align EMG to the IMUs. Measure it over many trials with
  `python tools/emg_sync.py --summary data`. For the true offset, tape an IMU to a Trigno sensor (or tap both
  together), tap sharply right after Start, record with accelerometer + gyroscope on, and run
  `python tools/emg_sync.py <trial folder> --imu L5 --slot 1`: offset of EMG sample 0 on the IMU time axis
  (± ~13 ms from the two accelerometer rates), and its distance from the timestamp window (`emg_sync_tap.json`).
- **Live EMG view** (Task recording → Live signals → *EMG*): each active sensor's signal (up to 8), *Raw* (min / max
  of every 5 ms, in mV) or *RMS* (moving 50 ms), scale *Auto* / ±0.2 / ±1 / ±5 mV, same 5 / 10 / 30 s window as the
  IMU plots, and each sensor's RMS over the window. It shows during a trial, and between trials with *Live view* on:
  the base then keeps streaming (nothing is saved outside trials) and a trial joins that stream at the next whole
  sample instead of sending `START`, so it starts without the ~2.6 s wait. `emg.json` `sync.file_start_in_stream`
  is the stream sample where the file begins; the sync window is shifted by it. *Live view* off (or Disconnect)
  sends `STOP`. The section is hidden while *Record EMG* is off.
- **Failures:** no SDK server, `START` refused, or no data within 3 s: the trial is recorded without EMG, with a
  warning and an `emg_start_error` event (no half EMG files), unless *Require EMG* is on (then it does not start).
  A stop trigger from a Trigger Module is noted (`emg_stop_trigger`).
- **Without a base station:** `start.bat --sim --sim-delsys` adds a simulated Trigno SDK server (it copies the real
  TCU 3.5.9 reply framing and START / STOP delays). **With one, but no IMU board:** `python tools/emg_hwcheck.py`
  records a few trials and checks them (whole samples, rates, file rows, sync window, per-sensor levels).

### When the WiFi drops

- **The SD card always has every frame.** When frames go missing on the link, the GUI fetches the SD file after
  *Stop* and fills the gaps (option in ⚙ Settings → IMU recording, on by default; or *Fetch SD* per recording).
- **All SD copies of a session at once.** In *Data review*, each session (date · participant) in the recordings list has
  **Fetch all SD · n**: it downloads the SD file of every board recording of that session that has no copy in its folder
  yet (task trials, calibration holds, jig recordings), oldest first, one after the other, and skips the ones already
  there. The button shows the progress and becomes *Cancel*; a recording cannot start while it runs. Each copy is
  checked against the frames that arrived over the link (`summary.json` → `sd_check`: common frames, time stamp and
  quaternion mismatches, frames missing in the SD file itself) before the gaps are filled. A file that holds another
  recording under the same number (card cleared or swapped since) is not used: it is kept as `wrong_sd_TRIALnnn.CSV`
  and reported. The result under the session head lists fetched / already here / failed, frames filled and still
  missing, and the reason for every failure. No firmware change (uses `#Fnnn`, firmware 2.3 or newer).
  `tests/test_sd_fetch_all.py`.
  *Fetch SD* works for any recording whose file is still on the card, not only the newest: the PC asks for the file
  by its number (`#F007` → `TRIAL007.CSV`, the name in `summary.json`). This needs firmware 2.3 (`@info … fetch=1`).
  With older firmware the PC falls back to `D`, which sends only the last closed file. Every board recording makes
  a new file (each task trial, each calibration hold, each jig recording), so there only the most recent one can be
  fetched; the GUI then says to flash 2.3 or to copy the file from the card.
- **A recording keeps going if the link is lost.** The GUI reconnects by itself. If *Stop* is pressed while the
  link is down, the PC files are closed and the board is told to stop as soon as the link is back.
- No SD card: recordings are saved on the PC only (the GUI warns).

## Command-line tools

Run from `imu_wireless/`. The tools with options list them with `--help`; the two hardware tests take the Teensy's COM port
(`python tools/i2c_cable_test.py COM5`; close the GUI first) and explain themselves at the top of the file.

| Tool | Use |
|---|---|
| `tools/gopro_sync.py` | video ↔ IMU offset from a tap (`video/sync_tap.json`); `--summary` over many trials |
| `tools/emg_sync.py` | EMG ↔ IMU offset from a tap (`emg_sync_tap.json`); `--summary` over many trials |
| `tools/emg_hwcheck.py` | records a few EMG trials with the Trigno base, without the IMU board, and checks them |
| `tools/restart_report.py` | groups `data/imu_restart_log.csv` into incidents and names the likely cause of each |
| `tools/hw_recover_test.py` | on the real Teensy over USB: leaves each IMU and mux stuck mid-byte (`#J`) and checks the bus recovery (`#R`, automatic, at boot) |
| `tools/i2c_cable_test.py` | on the real Teensy over USB: 400 kHz streaming (rates, I2C errors, drop-outs), 5 start-ups at 100 kHz, one bus recovery per bus; compare known-good wiring with new cables |
| `tools/themes/` | generates and validates the GUI colour themes (`static/themes.css`) |
| `tools/logo/` | the SIDLAB logo of the top bar as a vector drawing: `gen_logo.py` writes `static/img/sidlab_logo.svg` (tagline in the theme's text colour) and `sidlab_logo_light.svg` (dark tagline, for light backgrounds outside the GUI) from `params.json`; `fit_logo.py --check` compares the drawing with the lab's PNG |
| `host/sensor_correction.py` | accelerometer / gyroscope correction from a six-face jig calibration (`imu_corrected.csv`) |
| `host/mag_compare.py` | magnetometer comparison of a trial (`mag_compare.json`) |

## Link protocol

Packets in both directions: `A5 | type | length u16 | payload | Fletcher-16`.

| Type | Direction | Payload |
|---|---|---|
| `F` | Teensy → PC | frame u32, t_us u32, ok bits, fresh bits, IMU count, per IMU w x y z (int16, Q14), per IMU age_us (int32) |
| `X` | Teensy → PC | accelerometer (Q8 m/s²) and gyroscope (Q9 rad/s) of the next frame, only with extras on (`a` / `A`) |
| `T` | Teensy → PC | a text line: `#…` log, `@info`, `@stat` (every second), `@pod` (IMU scan result), `@pong`, `@rec start/stop`, `@dump …`, `@reset …` |
| `M` | Teensy → PC | magnetometer comparison on (`#V`, firmware 2.5), before a frame with a new sample: frame u32, npods u8, rotation-vector-new bits u8, field-new bits u8, per IMU rotation vector w x y z (int16 Q14), accuracy estimate (int16 Q12 rad), field x y z (int16 Q4 µT), status u8 (bits 1:0 rotation vector, 3:2 magnetometer accuracy) |
| `D` | Teensy → PC | SD file bytes: offset u32 + data (the PC confirms every 4 KB with `n`) |
| `B` | bridge → PC | `@bridge name=… mode=sta/ap ip=… rssi=… now=… via=tcp/now …` every second (`now_*`: the ESP-NOW side) |
| `B` | dongle → PC | `@dongle name=… link=0/1 peer=… ch=… rssi=… rate=… pair=… rx_s=… lost=… retx=…` every second, and `@seen name=… mac=… rssi=… linked=…` per bridge heard |
| `C` | PC → Teensy | command letters: `i` info, `p` ping, `s` status, `h` header, `r` restart IMUs, `S` start, `E` end, `D` send last SD file, `#Fnnn` send `TRIALnnn.CSV` (firmware 2.3), `n` / `x` download ack / abort, `#…` resets (see *Hardware reset*) |
| `Z` | PC → bridge | for the XIAO itself, not passed on: `restart` |
| `Y` | PC → dongle | for the dongle itself: `pair any`, `pair <address>`, `rate 0`…`rate 6`, `status`, `restart` |

The bridge reads the Teensy's stream packet by packet, so its own `B` packets never split one. Commands are framed,
so stray bytes (an ESP32 reset, noise) can never start or stop a recording. Over USB, plain command letters work
too (Arduino Serial Monitor), and `b` switches USB to the packets above.
