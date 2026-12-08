# Spine IMU DAQ

Acquisition system for spine kinematics and trunk muscle activity (SID Lab, Hanyang University): inertial measurement
units (IMUs) along the spine, surface EMG and video, recorded from one browser GUI on a Windows PC. The repository
holds the firmware, the PC software (Python server + browser GUI), the hardware design files and the documentation.

It contains **two systems**. They share ideas and some code, but run separately:

| | **IMU Wireless** (`imu_wireless/`) | **IMU DAQ, wired** (`host/`, `firmware/`) |
|---|---|---|
| Status | in active development and use (all changes since 2026-12) | the first system; kept working, not developed further at the moment |
| IMUs | 6 × Adafruit BNO085 (T1 T7 T12 L3 L5 S2) on a Teensy 4.1, 100 Hz | 8 × SparkFun BNO086 on a Teensy 4.1 (120 Hz, senior's firmware), or the 6-IMU set |
| Link to the PC | wireless: XIAO ESP32-S3 over WiFi, or ESP-NOW to a USB dongle; every recording also on the Teensy's SD card | USB, and each frame to the NI DAQ as a SYNC pulse + data packet |
| EMG | Delsys Trigno (Trigno SDK over TCP, started by the GUI) | 8 × MyoWare 2 on an NI USB-6363 |
| Video | GoPro cameras over USB (Open GoPro) | GoPro (USB or Bluetooth) |
| Time alignment | PC time stamps of every start / stop step, plus a tap test for the exact offset | IMU and EMG on the NI DAQ's clock |
| GUI | http://127.0.0.1:8766 | http://127.0.0.1:8765 |
| Documentation | [imu_wireless/README.md](imu_wireless/README.md) | [docs/imu_daq.md](docs/imu_daq.md) |

## How to start with Claude

The project was built with [Claude Code](https://code.claude.com/docs), and the quickest way into it is to ask Claude.
[CLAUDE.md](CLAUDE.md) at the top of the repository is the project description written for Claude: what the project
is, where everything is, how to run and test it, and the rules of the project. Claude Code reads it by itself at the
start of every session, so you do not have to explain the project first.

1. Install Claude Code (terminal, desktop app, IDE extension or web: see the link above).
2. Get the code: `git clone https://github.com/Juno31/imu-daq.git`
3. Open the folder with Claude: in a terminal, `cd imu-daq`, then `claude`.
4. Ask. Examples that work without any hardware:

   | To … | Ask Claude |
   |---|---|
   | get an overview | "Read CLAUDE.md and the two READMEs and explain how a recording goes from the IMUs to the files on the PC." |
   | see the GUI | "Start the IMU Wireless GUI with the board simulator and tell me what each of the six steps does." |
   | understand the data | "Which files does a task trial write, and which columns hold the joint angles?" |
   | check a method | "How is the heading restored after an IMU restart, and what does the method assume? Show me the code and the tests." |
   | change something | "Add … to the Task recording page. Write the test first, then run the simulator and show me the result." |
   | review the state | "Run the imu_wireless tests and tell me which failures are new compared with the list in CLAUDE.md." |

5. With hardware: Claude can compile and upload firmware with `arduino-cli` and start the GUI on the lab PC. It
   cannot see the hardware, so tell it what the board and the GUI show (Claude then reads the GUI log and the
   recording's files). The documentation says for each feature whether it was tested on the hardware or only on the
   simulator.

When a change alters how the system is used or built, ask Claude to update the README of that part and `CLAUDE.md`
in the same change, so the description Claude reads stays true.

## System overview (IMU Wireless)

![Overall wiring of the wireless spine IMU system: PC, Trigno base, GoPro cameras, USB dongle, XIAO ESP32-S3 bridge, Teensy 4.1, two muxes and six IMUs](docs/system_diagram/system_diagram.png)

Vector version and generator: [docs/system_diagram/](docs/system_diagram/). Items marked † in the drawing are not
confirmed by the repository. The wired system has its own drawing: [docs/architecture.html](docs/architecture.html)
and the wiring pages in [hardware/wiring/](hardware/wiring/).

A session in the IMU Wireless GUI has six steps: 1 Connect & check, 2 Session & participant, 3 Calibration (jig
alignment, still hold, forward bend, EMG offset), 4 Task recording, 5 MVC / RVC, 6 Data review. Each task trial is a
folder with the IMU frames (`imu.csv`, gaps filled from the SD copy in `imu_filled.csv`), the sensor-to-sensor
orientations and joint angles (`spine_kinematics.csv`), the EMG, the videos, the events with their times
(`events.csv`) and the calibration used. Details: [imu_wireless/README.md](imu_wireless/README.md).

## Quick start

Windows, Python 3.10 to 3.12 (tested on 3.11).

**IMU Wireless** (no hardware needed with the simulator):

```
imu_wireless\setup.bat          once: Python packages and the "IMU Record" desktop shortcut
imu_wireless\start.bat          the GUI with the hardware
imu_wireless\start.bat --sim    the GUI with the board simulator
```

Add `--sim-delsys` for a simulated Trigno base and `--sim-gopro 2` for two simulated cameras. On another operating
system the simulator also runs with `python imu_wireless/host/server.py --sim` (the Delsys Trigno Control Utility
itself is Windows only). Firmware, wiring and every GUI step: [imu_wireless/README.md](imu_wireless/README.md).

**IMU DAQ, wired:** `setup.bat`, then `start.bat` in the repository's top folder. It needs the NI-DAQmx driver.
Install, wiring, time sync and file formats: [docs/imu_daq.md](docs/imu_daq.md).

## Folder map

| Path | Content |
|---|---|
| `CLAUDE.md` | the project description for Claude (see above) |
| `imu_wireless/` | **the wireless system**, complete in this folder |
| `imu_wireless/firmware/` | `teensy_imu_wifi` (Teensy 4.1: IMUs, SD card), `esp32_wifi_bridge` (XIAO ESP32-S3: WiFi + ESP-NOW), `esp32_espnow_dongle` (XIAO ESP32-C3 on the PC) |
| `imu_wireless/host/` | Python server (`server.py`), link, recorder, calibration, EMG, GoPro, simulators (`sim_*.py`), browser GUI (`static/`), tests (`tests/`) |
| `imu_wireless/tools/` | command-line tools: tap synchronisation for video and EMG, hardware checks, restart report, GUI themes |
| `imu_wireless/hardware/` | wiring drawing, KiCad schematic, housings and enclosure (generator scripts and printable files) |
| `host/` | the wired system's Python server and browser GUI |
| `firmware/` | the wired system's sketches: `teensy_spine_imu` (6-IMU version of the senior's brace firmware), `imu_daq_teensy` (7 IMUs), `imu_daq` (two IMUs on a XIAO ESP32), `bench/` (wiring checks) |
| `hardware/wiring/` | the wired system's pin-level drawings (Teensy, muxes, NI USB-6363, EMG) |
| `hardware/jig/` | the IMU calibration jig: generator script, printable files, fit validation |
| `hardware/dimension/` | manufacturers' dimension drawings and CAD files of the boards, with sources (`sources.json`; README in Korean) |
| `docs/` | `data_dictionary.md` + `.csv` + `.xlsx` (every column and key of the recordings of both systems), `imu_daq.md` (wired system), `architecture.html`, `system_diagram/`, `presentation/` (progress slides, 2026-11) |
| `archive/old-patches/` | patches saved from earlier work; all are in `main` already, kept for reference only |
| `setup.bat`, `start.bat`, `make_shortcut.ps1`, `requirements.txt`, `environment.yml`, `assets/` | set-up and start of the wired system |

Recordings are written to `data/` next to each system's `host/` folder. `data/` is not in the repository: it holds
participants' data.

## Tests

No hardware needed. IMU Wireless: `python -m unittest discover -s host/tests` in `imu_wireless/` (some tests also use
`node` and `g++` and are skipped without them). Wired system: `python host/tests/test_sidlab_link.py`. The tests that
are known to fail, and why, are listed in [CLAUDE.md](CLAUDE.md).
