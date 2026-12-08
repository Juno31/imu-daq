# Data dictionary — recordings of both systems (IMU, EMG, events, calibration)

Every file a recording holds, and every column or key in it: type, unit, frame and sign convention, sample rate,
time base, and the line of code that writes it. Sections 2 to 5 describe the wireless system (`imu_wireless/`, in
use); the wired system (NI USB-6363, MyoWare EMG; 18 older recordings) has its own part in each section and its
tables in 6.2.

- **Machine-readable copy:** [data_dictionary.csv](data_dictionary.csv) (one row per column / key, with a `system`
  column; opens in pandas or R). The tables in section 6 are generated from it.
- **Excel workbook:** [data_dictionary.xlsx](data_dictionary.xlsx), the same rows with one sheet per system, filters
  and wrapped text. Generated from the csv (`--xlsx`); edit the csv, not the workbook.
- **List of the recordings on a PC:** `tools/data_dictionary.py --index` writes one row per recording (section 2).
- **State:** written 2026-12-08 against `main` 6582fdf (wireless firmware 2.7, GUI server 1.0.0).

## 1. How each statement was established

The last column of every table says where the statement comes from.

| Basis | Meaning |
|---|---|
| `code` | Read from the code that writes the value (linked in *Written by*). Not seen in the recordings that were checked. |
| `code+data` | Read from the code, and the column / key was found with that name in real recordings (see below). For a row that names several keys, at least one of them was found. |
| `data` | Found in real recordings; the writer is the GUI page, which sends the value as it is. |

Units of the sensor values (m/s², rad/s, µT, Q-point scalings, report numbers) are the ones the firmware comments
give for the BNO085 SH-2 reports, and for the EMG the unit the Trigno SDK itself reports per channel. They were not
looked up again in the manufacturers' documents for this dictionary. Where a convention could be tested on data, it
was (section 5); what could not be tested is listed in section 7.

**Recordings used for the check** (lab PC, read only): the whole data folder as of 2026-12-08, sessions 261207 and
261208: 148 IMU trials, 182 EMG recordings (67 of them MVC / RVC repetitions), 76 trials with the magnetometer
comparison, 53 with a fetched SD copy, 43 with video. Firmware 2.4 (72 recordings), 2.5 (1) and 2.6 (75); the trial of the numerical checks used 2.6 and the USB dongle link. The numerical checks of
section 5 were run on one trial (subject S017, task `flexion`, trial 01, 2026-12-07, 37.35 s).

**Wired system:** the whole top-level `data/` folder of the lab PC, 18 recordings of 2026-11-18 to 2026-11-27 (bench
tests and one subject id), made with three firmware generations: `imu_daq` 1.3.0 (2 IMUs), `imu_daq` 2.1.2 to 2.5.3
(6 or 7 IMUs) and the SID Lab brace firmware `teensy_spine_imu` (6 or 8 IMUs, 120 Hz). Column names, JSON keys and
event types were compared; no numerical check of units or frames was run on wired data, so its units are the ones
the firmware comments state.

## 2. Where the files are

```
imu_wireless/data/
  imu_restart_log.csv  imu_starts.json  participants.xlsx  link_tests/     (not per recording)
  <date>/                                   yymmdd, e.g. 261207
    <subject>/                              e.g. S017
      session_record.json                   session + participant form (personal data)
      jig_alignment.json                    jig alignment of this session
      spine_cal.json                        current calibration (still hold, forward bend, heading offsets)
      <subject>_<task>_trialNN/             one recording (task trial, or calibration: calstill, calbend, jigcal)
        imu.csv  events.csv  session.json  summary.json
        mag.csv  mag_compare.json                      magnetometer comparison on
        sd_TRIALnnn.CSV  imu_filled.csv                SD copy fetched
        spine_kinematics.csv  spine_kinematics.json    task trials with a calibration
        <emg>.csv  <emg>_aux.csv  <emg>_timing.csv  emg.json  emg_normalization.json     EMG on
        video/video.json  video/<trial>_camN.mp4                                           GoPro on
        session_record.json  jig_alignment.json  spine_cal.json      copies taken at the start
      mvc_rvc/
        normalization.json  normalization.csv
        <subject>_mvc-<test>_repNN/  <subject>_rvc-<test>_repNN/  <subject>_rest_repNN/
          <emg>.csv  <emg>_aux.csv  <emg>_timing.csv  emg.json  mvc.json                 EMG only, no IMU
```

`<emg>` is the EMG file name set in Settings (default `emg`; the lab PC uses `EMG`). `emg.json` always has this
name and lists the names actually used under `files`. IMU names (`<IMU>`) are `T1 T7 T12 L3 L5 S2`; EMG column
names (`<SENSOR>`) are the names typed in Settings (on the lab PC `LES_R LES_L MF_R MF_L OB_R OB_L`).

**Task keys** (`<task>` in the folder name and `session.json` `task`) come from
[tasks.json](../imu_wireless/host/static/tasks.json): `walking` (Walking), `sit2stand` (5-Sit-to-Stand), `pickup` (Light Pick-Up), `flexion` (Upper Body Flexion), `lateral` (Lateral Bending), `rotation` (Axial Rotation), `lifting` (Light Lifting), `frt` (Functional Reach Test (FRT)), `singleleg` (Single-leg Stance). Calibration recordings use `calstill` (still hold),
`calbend` (forward bend), `calrezero` (heading re-zero) and `jigcal` (six-face jig calibration). The wired system
has the same nine task keys in its own `host/static/tasks.json`, plus `static_cal`, `emg_rest`, `emg_rvc` and
`emg_mvc`-type normalization recordings and free bench labels.

**Wired system** (`data/` at the top of the repository):

```
data/
  calibration_last.json  spine_cal_last.json  expinfo_last.json            (GUI state, not per recording)
  <date>/<subNN>/                           yymmdd / sub01 ...
    session_info.json  participant.json  jig_alignment.json  setup_check.json  emg_norm.json     per date + subject
    <subNN>_<task>_trialNN/    <subNN>_static_cal/         a repeat of the same name gets _2, _3 ...
      imu.csv  events.csv  clock_sync.csv  session.json  summary.json
      imu_synced.csv                                   imu.csv + PC time + DAQ time: the file to analyse
      daq_raw.f32  daq_meta.json  daq_pulses.csv  emg.csv      DAQ recorded (SYNC + EMG)
      imu_daq.csv                                      IMU packets on the DAQ data line (SID Lab firmware)
      imu_samples.csv                                  firmware that sends every sensor sample
      imu_sd.csv  imu_live.csv                         Teensy SD copy used
      spine_cal.json  calibration.json  setup_check.json     copies taken at the start
      video/video.json  video/<trial>_camN.mp4
```

**Which recordings exist** is not part of this dictionary, because the list names subjects' ids and the repository
is public. Make it on the PC that holds the data (the output file is ignored by git):

```
cd imu_wireless
python tools/data_dictionary.py --index data --out trial_index_wireless.csv
python tools/data_dictionary.py --index ../data --system wired --out trial_index_wired.csv
```

One row per recording: folder, date, subject id, task, trial, firmware, frame period, duration, frames, missing
frames, IMUs, whether `imu_filled.csv` exists (wireless) or the SYNC check passed (wired), EMG rate, samples and
channel names, number of videos, and the files in the folder. All values are read from `session.json`,
`summary.json`, `emg.json` / `daq_meta.json` and `mvc.json`.

## 3. Signals at a glance

| Signal | File and columns | Unit | Rate | Frame |
|---|---|---|---|---|
| Orientation (game rotation vector, no magnetometer) | `imu.csv` `<IMU>_w,_x,_y,_z` | unit quaternion | 100 Hz frames; new sample when `<IMU>_fresh` = 1 | sensor axes → that IMU's own world frame (Z up, heading arbitrary) |
| Accelerometer (with gravity) | `imu.csv` `<IMU>_ax,_ay,_az` | m/s² | 50 Hz requested, new when `<IMU>_acc_new` = 1 | sensor axes |
| Gyroscope | `imu.csv` `<IMU>_gx,_gy,_gz` | rad/s | 50 Hz requested, new when `<IMU>_gyr_new` = 1 | sensor axes |
| Orientation with magnetometer (rotation vector) | `mag.csv` `<IMU>_mw,_mx,_my,_mz` | unit quaternion | 10 / 50 / 100 Hz (setting) | sensor axes → magnetic world frame (Z up) |
| Magnetic field | `mag.csv` `<IMU>_bx,_by,_bz` | µT | as above | sensor axes |
| Sensor-to-sensor orientation, joint angles, kyphosis / lordosis | `spine_kinematics.csv` | unit quaternion, deg | one row per frame | lower sensor's frame; body frame (X left, Y posterior, Z up) |
| EMG | `<emg>.csv` `<SENSOR>_emg` | V | 2000 Hz (fixed rate mode) | — |
| Trigno AUX channels | `<emg>_aux.csv` `<SENSOR>_aux1..9` | depends on the sensor mode | 148.148 Hz | — |
| EMG references (MVC, RVC, rest) | `mvc_rvc/normalization.csv` / `.json` | mV (RMS) | per participant | — |

**Quaternions** are written real part first (w, x, y, z), unit length, Hamilton product:
`v_world = q ⊗ v_sensor ⊗ conj(q)`. The game rotation vector of each BNO085 has its own heading zero, set when that
chip starts. Two IMUs can therefore be compared only after the jig alignment (`spine_cal.json` `align`), and an IMU
that restarts gets a new heading (`events.csv` `imu_restart`, `session.json` `jig_zero`).

**Wired system:** `imu_synced.csv` has the same quaternion columns (`<IMU>_w,_x,_y,_z`, game rotation vector unless
`session.json` `orientation_mode` is `rv`) at the frame rate of `session.json` `firmware.frame_us` (20000, 10000 or
8333 µs in the 18 recordings). Firmware `imu_daq` adds accelerometer (m/s²), gyroscope (rad/s) and magnetometer (µT)
columns with `_new` flags; the SID Lab firmware adds `<IMU>_age_us` instead. EMG is `emg.csv` `EMG1_V` … `EMG8_V`
(or `EMG01_V` …): volts at the DAQ input, 20 kHz, with the muscle of each channel in `daq_meta.json`
`channel_labels` (the channel map changed between 2026-11-19 and 2026-11-27).

## 4. Clocks and synchronisation

Three clocks appear in the files. None of them is synchronised to another by hardware.

| Clock | Columns | What it is |
|---|---|---|
| Board clock | `t_us` (`imu.csv`, `events.csv`, SD copy), `t_s` of `spine_kinematics.csv` | Teensy `micros()` at each 100 Hz timer tick. The time axis of the IMU data. |
| PC clock | every `pc_time_s`, every `t_..._unix`, `emg.json` `start` / `stop` / `sync`, `mvc.json` `cues` | Python `time.time()` on the lab PC: seconds since 1970-01-01 UTC. Arrival or command times. |
| EMG sample clock | `sample`, `t_s` of the EMG files | Sample counter of the Trigno system; `t_s = sample / fs` with the nominal rate. |

- **IMU time** used by Review and the tools: `(t_us − t_us of the first row of imu.csv) / 1e6` seconds.
- **PC clock → IMU time:** `pc_time_s` of a frame is its arrival time, later than the frame by the link delay.
  The code maps through the frame that arrived fastest: `IMU time = PC time − min(pc_time_s − IMU time)`
  ([review_data.py](../imu_wireless/host/review_data.py), `_pc_to_imu`). The result is late by the smallest link
  delay of that recording, which the files do not contain.
- **Events:** `events.csv` gives each event on both clocks (`pc_time_s`, `t_us`). The `frame` of rows from before
  the `start` row is the board's frame counter from before the recording, not a row of `imu.csv`; `t_us` is valid
  throughout.
- **EMG ↔ IMU:** the PC time at which EMG sample 0 was taken is known only as a window, `emg.json`
  `sync.emg_t0_window` (3.29 s wide in the checked recordings, because the SDK answers START late). Review and
  the MVC analysis place sample 0 at the upper end of the window, which is late by at most the delay between a
  sample being taken and its arrival on the PC. A tap seen by an IMU and by a Trigno sensor's accelerometer
  (`tools/emg_sync.py` → `emg_sync_tap.json`) measures the offset; with the sensors in EMG-only mode (as in the
  checked recordings) there is no Trigno accelerometer channel to do this with.
- **Video ↔ IMU:** the first video frame lies between `gopro_start_sent` and `gopro_start_encoding` (0.70 and
  0.78 s apart for the two cameras of the checked trial). A tap gives the offset (`tools/gopro_sync.py` →
  `video/sync_tap.json`), or it is set by hand in Review (`video/sync.json`).
- **Start / stop tone:** `beep_start` / `beep_stop` rows are the PC time at which the browser says the tone began,
  including the browser's own estimate of the audio output delay. The real delay of the speakers was not measured.

Order at Start: cameras, then EMG, then the IMU start command; at Stop: IMU, then EMG (after a short tail), then
cameras. EMG and video therefore cover the whole IMU recording.

**Wired system:** here the IMU and the EMG do share a hardware time base. The board raises its SYNC line at every
frame and the NI DAQ samples that line together with the EMG, so `imu_synced.csv` `daq_time_s` and `emg.csv`
`daq_time_s` are the same clock (one DAQ sample = 50 µs at 20 kHz), and `emg.csv` `imu_frame` names the frame of
every EMG sample. This holds only where `summary.json` `daq_sync.ok` is true: 11 of the 16 recordings with DAQ data;
in the others `daq_time_s` can be partly or wholly missing. `pc_unix_s` comes from ping round trips over USB
(`clock_sync.csv`); 8 of the 18 recordings have no pings and therefore no `pc_unix_s`.

## 5. Checks on real data

Run on the trial named in section 1; scripts were not kept in the repository.

| Check | Result |
|---|---|
| Column names of every csv, top-level keys of every JSON and every `events.csv` kind in the data folder against this dictionary (`tools/data_dictionary.py --data`) | 0 columns, keys or kinds outside the dictionary in 2384 files compared by content (148 `imu.csv`, 53 SD copies, 53 `imu_filled.csv`, 76 `mag.csv`, 148 `events.csv`, 115 `spine_kinematics.csv`, 182 sets of EMG files, 67 `mvc.json`, and the JSON files next to them). 16 dictionary rows had no file or value to compare with (basis `code`) |
| `frame` step and `t_us` step in `imu.csv` | always 1 and 10000 µs (3736 frames, none missing) |
| Quaternion norm | 0.9999 to 1.0000 |
| `q ⊗ a ⊗ conj(q)` (accelerometer turned into the world frame), median | (−0.01, −0.02, +9.62), (0.00, 0.00, +9.97), (−0.01, 0.00, +9.77) m/s² for T1, L3, S2: the quaternion takes sensor axes to a Z-up world, and the accelerometer reads +g upward |
| Gyroscope against the rotation rate computed from consecutive quaternions (sensor axes, x axis, flexion trial) | slope 0.98 to 0.99, r = 0.98 to 0.99: rad/s, sensor axes. The y and z axes moved too little in this trial to test |
| `<IMU>_j*` against `conj(q_mean) ⊗ q` | largest difference 5·10⁻⁵ (rounding) |
| Share of frames with a new sample | quaternion 0.875 to 0.882 (magnetometer comparison on at 10 Hz), gyroscope 0.497 to 0.498, accelerometer 0.623 to 0.629. The accelerometer delivers more new samples than the 50 Hz asked for; the reason was not investigated |
| `pc_time_s − t_us` over the trial | spread 40.5 ms (median 9.5 ms above the minimum): arrival jitter of the dongle link |
| Rotation vector: norm; accelerometer turned by it | 1.0000; (−0.02, 0.01, +9.62) m/s²: Z up as well |
| Magnetic field: magnitude; turned into the rotation vector's world frame | 49.2 and 50.4 µT (T1, L3); (0.0, +27.9, −40.4) and (0.0, +28.5, −41.6) µT: the horizontal field lies along +Y and the field points downward |
| `mag.csv` rows with a new rotation vector | 9.99 and 10.01 per second at the 10 Hz setting |
| EMG `t_s` against `sample / 2000`; AUX `t_s` against `sample / 148.148` | identical; within 5·10⁻⁷ s |
| EMG rate measured on the PC clock (`emg.json`) | 1999.979 Hz; AUX 148.147 Hz |
| AUX values | all 0 (sensors in mode 40, EMG only, `aux_channels` = 0) |
| `spine_kinematics.csv` `t_s` against `imu.csv` `t_us`; norm of `rel_*` | identical; 1.000000 |

**Whole wireless data folder** (2026-12-08; values read from `summary.json`, `session.json`, `emg.json`, and the
`_ok` and `_emg` columns of every file):

| Quantity | Result |
|---|---|
| Recordings | 148 IMU recordings (146 of session 261207, 2 of 261208): 114 task trials of 9 tasks, 18 `calstill`, 9 `calbend`, 6 `calrezero`, 1 `magtest`; 67 MVC / RVC / rest repetitions (EMG only); 27 recordings hold 3 downloaded video files each |
| Frames lost on the link (`summary.json` `missing_pct`) | median 0, largest 9.17 %; above 1 % in 13 recordings. 53 recordings have `imu_filled.csv` |
| New samples per second per IMU (`summary.json` `rates_hz`) | quaternion: median 87.5, range 9.7 to 93.1; accelerometer: median 62.2, range 6.8 to 63.6; gyroscope: median 49.6, range 5.4 to 50.1. The low ends are IMUs that stopped during a recording |
| Recordings in which an IMU has `<IMU>_ok` = 0 in more than 1 % of the frames | 18 of 148 (largest share 89 %). Such frames repeat the last quaternion: treat them as missing |
| Jig-relative columns (`<IMU>_j*`) valid (`session.json` `jig_zero.valid`) | true in 2 of 147 recordings that have the key: in all others every IMU had restarted since the jig alignment, so the `_j*` columns of those recordings are not usable as jig-relative orientation |
| EMG | 182 recordings, all sensors in mode 40 (EMG only), nominal 2000 Hz; rate measured on the PC clock 1999.0 to 2001.0 Hz (median 1999.99) |
| Width of `emg.json` `sync.emg_t0_window` | 2.54 to 4.08 s, median 3.29 s |
| EMG columns that are exactly 0 for a whole recording | `OB_R_emg` and `OB_L_emg` in repetitions 2 and 3 of the MVC test `esmf` of S016, S017 and S018 (6 recordings); all six channels in the `magtest` recording. The cause was not investigated |

**Wired data folder:** `tools/data_dictionary.py --data ../data --system wired` on the 18 recordings: 0 columns, keys
or event types outside the dictionary; 4 dictionary rows had nothing to compare with (basis `code`). All 18 have 0
missing frames; the SYNC check passed in 11 of 16 recordings with DAQ data.

## 6. Files, columns and keys

`<IMU>`, `<SENSOR>`, `<UP>`, `<LO>`, `<JOINT>`, `<TEST>`, `<CAM>` stand for names, `<N>` for a number. A row with several fields
describes them together. For JSON files the top-level keys are listed, with nested keys where they carry data.

<!-- BEGIN GENERATED TABLES (tools/data_dictionary.py --update) -->

### 6.1 IMU Wireless (`imu_wireless/data/`)

#### `imu.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `frame` | int | count | Frame number counted by the Teensy. 0 = first frame after the start command 'S'; +1 every frame period. A jump in the sequence = frames that did not arrive over the link (summary.json 'gaps'; imu_filled.csv has them from the SD copy). | 100 Hz nominal (session.json frame_us = 10000 us) | [recorder.py:241](../imu_wireless/host/recorder.py#L241)<br>[teensy_imu_wifi.ino:32](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L32)<br>[teensy_imu_wifi.ino:106](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L106) | code+data |
| `t_us` | int | us | Teensy clock (micros()) at the frame's timer tick. Zero = Teensy power-up, not synchronized to the PC clock. The board sends 32 bits (wraps every 71.6 min); the PC adds 2^32 at each wrap seen since it connected, so the column does not wrap inside imu.csv. | board clock; step 10000 us between consecutive frames | [teensy_imu_wifi.ino:186](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L186)<br>[server.py:1097](../imu_wireless/host/server.py#L1097)<br>[server.py:123](../imu_wireless/host/server.py#L123) | code+data |
| `pc_time_s` | float (4 decimals) | s, Unix epoch | PC clock (Python time.time()) when the frame's packet was decoded on the PC. Includes the link delay and its jitter (40 ms spread over the USB dongle in the checked trial), so use t_us for intervals and pc_time_s only to tie the board clock to the PC clock. | PC clock; one value per frame | [server.py:1092](../imu_wireless/host/server.py#L1092)<br>[recorder.py:241](../imu_wireless/host/recorder.py#L241) | code+data |
| `<IMU>_ok` | 0 / 1 | flag | 1 = this BNO085 was running (firmware phase RUN) at the frame tick. With 0 the quaternion columns repeat the last value the IMU gave (the firmware does not clear it) and &lt;IMU&gt;_age_us is 0. | per frame | [teensy_imu_wifi.ino:261](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L261)<br>[bno085.h:145](../imu_wireless/firmware/teensy_imu_wifi/bno085.h#L145) | code+data |
| `<IMU>_fresh` | 0 / 1 | flag | 1 = a new game rotation vector report was read from this IMU since the previous frame; 0 = the quaternion in this row is the same sample as in the row before. summary.json rates_hz.&lt;IMU&gt;.quat = number of fresh rows per second. | per frame | [teensy_imu_wifi.ino:919](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L919)<br>[recorder.py:247](../imu_wireless/host/recorder.py#L247) | code+data |
| `<IMU>_w`<br>`<IMU>_x`<br>`<IMU>_y`<br>`<IMU>_z` | float (5 decimals) | unit quaternion (w, x, y, z) | BNO085 Game Rotation Vector (SH-2 report 0x08: fusion of accelerometer and gyroscope, no magnetometer), real part first. Resolution 1/16384 (Q14). Hamilton convention, sensor axes to that IMU's world frame: v_world = q * v_sensor * conj(q). World Z points up; the heading (rotation about Z) is arbitrary, set when that IMU starts, so it differs between IMUs and changes when an IMU restarts. Not corrected or aligned in any way. | newest sample at the frame tick; BNO085 report interval 10000 us (100 Hz requested) | [bno085.cpp:207](../imu_wireless/firmware/teensy_imu_wifi/bno085.cpp#L207)<br>[bno085.cpp:17](../imu_wireless/firmware/teensy_imu_wifi/bno085.cpp#L17)<br>[link.py:104](../imu_wireless/host/link.py#L104)<br>[teensy_imu_wifi.ino:109](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L109) | code+data |
| `<IMU>_age_us` | int | us | Frame time minus the Teensy time at which this IMU's newest quaternion report was read over I2C (t_us - age_us = read time). 0 when &lt;IMU&gt;_ok = 0. It is the read time on the Teensy, not the BNO085's own sample time stamp (the SH-2 time base reports are skipped). | per frame | [teensy_imu_wifi.ino:264](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L264)<br>[bno085.cpp:180](../imu_wireless/firmware/teensy_imu_wifi/bno085.cpp#L180) | code+data |
| `<IMU>_ax`<br>`<IMU>_ay`<br>`<IMU>_az` | float (4 decimals) | m/s^2 | BNO085 Accelerometer report (SH-2 0x01: calibrated by the chip, gravity included), in the sensor's own axes. Resolution 1/256 m/s^2 (Q8). At rest the axis pointing up reads about +9.8. Each row holds the newest sample; &lt;IMU&gt;_acc_new marks the rows where it is new. Only with accelerometer + gyroscope recording on (session.json 'extras'). Empty when the 'X' packet of that frame did not arrive. | 50 Hz requested (EXTRAS_US 20000; session.json extras_hz), carried in 100 Hz frames | [bno085.cpp:18](../imu_wireless/firmware/teensy_imu_wifi/bno085.cpp#L18)<br>[link.py:68](../imu_wireless/host/link.py#L68)<br>[teensy_imu_wifi.ino:113](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L113)<br>[recorder.py:190](../imu_wireless/host/recorder.py#L190) | code+data |
| `<IMU>_gx`<br>`<IMU>_gy`<br>`<IMU>_gz` | float (5 decimals) | rad/s | BNO085 calibrated gyroscope report (SH-2 0x02), angular velocity in the sensor's own axes. Resolution 1/512 rad/s (Q9). Newest sample; &lt;IMU&gt;_gyr_new marks the rows where it is new. Only with 'extras' on. | 50 Hz requested (EXTRAS_US 20000), carried in 100 Hz frames | [bno085.cpp:19](../imu_wireless/firmware/teensy_imu_wifi/bno085.cpp#L19)<br>[link.py:69](../imu_wireless/host/link.py#L69) | code+data |
| `<IMU>_acc_new`<br>`<IMU>_gyr_new` | 0 / 1 | flag | 1 = a new accelerometer / gyroscope sample arrived since the previous frame (and the IMU was ok); 0 = the row repeats the last sample. summary.json rates_hz.&lt;IMU&gt;.acc / .gyr = number of new rows per second. | per frame | [teensy_imu_wifi.ino:922](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L922)<br>[link.py:70](../imu_wireless/host/link.py#L70) | code+data |
| `<IMU>_jw`<br>`<IMU>_jx`<br>`<IMU>_jy`<br>`<IMU>_jz` | float (5 decimals) | unit quaternion (w, x, y, z), w &gt;= 0 | conj(q_jig) * q, with q_jig = that IMU's mean quaternion while all IMUs sat in the alignment jig (jig_alignment.json imus.&lt;IMU&gt;.q_mean): the IMU's rotation since the jig pose, identity in the jig pose. Empty where &lt;IMU&gt;_ok = 0. Present only when the subject folder had a jig_alignment.json at the start. Not valid for an IMU that restarted after the alignment: check session.json jig_zero.valid / restarted_since. The joint angles do not use these columns (they use spine_cal.json 'align'). | per frame, computed on the PC | [recorder.py:136](../imu_wireless/host/recorder.py#L136)<br>[recorder.py:114](../imu_wireless/host/recorder.py#L114)<br>[server.py:1194](../imu_wireless/host/server.py#L1194) | code+data |

#### `imu_filled.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `(all imu.csv columns)` | as imu.csv | as imu.csv | imu.csv with every frame that is missing there taken from the SD copy, one row per frame number from 0 to the last frame. In rows taken from the SD copy pc_time_s is empty, t_us is the SD file's value (32 bit, not unwrapped: it can be 2^32 lower than its neighbours if the board clock wrapped since the PC connected) and the &lt;IMU&gt;_j* columns are computed from the SD quaternions. Review, spine_kinematics.csv and the tools read this file when it exists. | as imu.csv | [recorder.py:387](../imu_wireless/host/recorder.py#L387)<br>[recorder.py:436](../imu_wireless/host/recorder.py#L436) | code+data |
| `src` | text | link / sd | Where the row came from: 'link' = the row of imu.csv, 'sd' = taken from sd_TRIALnnn.CSV. | per frame | [recorder.py:430](../imu_wireless/host/recorder.py#L430) | code+data |

#### `sd_TRIALnnn.CSV`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `F` | text | literal 'F' | Line tag: every frame line (and the header line) starts with 'F'. Lines of another width or tag are ignored by the PC. | one line per frame | [teensy_imu_wifi.ino:269](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L269)<br>[recorder.py:406](../imu_wireless/host/recorder.py#L406) | code+data |
| `frame`<br>`t_us` | int | count, us | As imu.csv, written by the Teensy itself. t_us is the 32 bit micros() value (wraps every 71.6 min, not unwrapped). There is no pc_time_s. | 100 Hz | [teensy_imu_wifi.ino:939](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L939) | code+data |
| `<IMU>_ok`<br>`<IMU>_fresh`<br>`<IMU>_w`<br>`<IMU>_x`<br>`<IMU>_y`<br>`<IMU>_z`<br>`<IMU>_age_us` | as imu.csv | as imu.csv | Same values as imu.csv, printed by the Teensy with 5 decimals, for every IMU of the board (also IMUs excluded in the GUI: session.json excluded_imus). The PC checks them against imu.csv when the file is fetched (summary.json sd_check: same t_us, quaternions within 2e-4). | 100 Hz | [teensy_imu_wifi.ino:942](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L942)<br>[recorder.py:346](../imu_wireless/host/recorder.py#L346) | code+data |
| `<IMU>_ax`<br>`<IMU>_ay`<br>`<IMU>_az`<br>`<IMU>_gx`<br>`<IMU>_gy`<br>`<IMU>_gz`<br>`<IMU>_acc_new`<br>`<IMU>_gyr_new` | as imu.csv | m/s^2, rad/s, flag | As imu.csv; present when accelerometer + gyroscope streaming was on. | 50 Hz samples in 100 Hz lines | [teensy_imu_wifi.ino:949](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L949) | code+data |
| `<IMU>_mw`<br>`<IMU>_mx`<br>`<IMU>_my`<br>`<IMU>_mz`<br>`<IMU>_rv_err`<br>`<IMU>_bx`<br>`<IMU>_by`<br>`<IMU>_bz`<br>`<IMU>_rv_acc`<br>`<IMU>_mag_acc`<br>`<IMU>_rv_new`<br>`<IMU>_mag_new` | as mag.csv | as mag.csv | The magnetometer comparison values (see mag.csv), here as extra columns of every frame line (newest value; the _new flags mark new samples). Present when the comparison was on. | 10 / 50 / 100 Hz samples in 100 Hz lines | [teensy_imu_wifi.ino:275](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L275)<br>[teensy_imu_wifi.ino:277](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L277) | code+data |

#### `mag.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `frame` | int | count | Frame number the values belong to; join with imu.csv 'frame'. One row per frame in which at least one IMU had a new rotation vector or magnetic field sample (not every frame). Rows are in arrival order, which over the USB dongle is not always frame order. | rows at the comparison rate (session.json magnetometer.rate_hz: 10, 50 or 100 Hz) | [recorder.py:204](../imu_wireless/host/recorder.py#L204)<br>[teensy_imu_wifi.ino:928](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L928) | code+data |
| `pc_time_s` | float (4 decimals) | s, Unix epoch | PC clock when the 'M' packet was decoded on the PC. | PC clock | [recorder.py:271](../imu_wireless/host/recorder.py#L271) | code+data |
| `<IMU>_mw`<br>`<IMU>_mx`<br>`<IMU>_my`<br>`<IMU>_mz` | float (5 decimals) | unit quaternion (w, x, y, z) | BNO085 Rotation Vector (SH-2 report 0x05: accelerometer + gyroscope + magnetometer), sensor axes to a world frame with Z up and the heading tied to the magnetic field at that sensor. Same convention as &lt;IMU&gt;_w.._z. Recorded for comparison only: no angle in any other file uses it. In the checked trial the measured field, turned into this world frame, was about (0, +28, -40) uT: horizontal part along +Y. | requested at the comparison rate; value = newest sample | [bno085.cpp:21](../imu_wireless/firmware/teensy_imu_wifi/bno085.cpp#L21)<br>[link.py:85](../imu_wireless/host/link.py#L85)<br>[bno085.cpp:189](../imu_wireless/firmware/teensy_imu_wifi/bno085.cpp#L189) | code+data |
| `<IMU>_rv_err` | float (4 decimals) | rad | The BNO085's own accuracy estimate of the rotation vector (field 'accuracy estimate' of report 0x05), resolution 1/4096 rad (Q12). | with the rotation vector | [link.py:86](../imu_wireless/host/link.py#L86)<br>[bno085.cpp:192](../imu_wireless/firmware/teensy_imu_wifi/bno085.cpp#L192) | code+data |
| `<IMU>_bx`<br>`<IMU>_by`<br>`<IMU>_bz` | float (2 decimals) | uT | BNO085 calibrated magnetic field (SH-2 report 0x03), sensor axes, resolution 1/16 uT (Q4). | requested at the comparison rate; value = newest sample | [bno085.cpp:20](../imu_wireless/firmware/teensy_imu_wifi/bno085.cpp#L20)<br>[link.py:87](../imu_wireless/host/link.py#L87) | code+data |
| `<IMU>_rv_acc`<br>`<IMU>_mag_acc` | int 0..3 | status | Accuracy status bits the BNO085 sends with the rotation vector / the magnetic field report: 0 unreliable, 1 low, 2 medium, 3 high. | with each sample | [link.py:88](../imu_wireless/host/link.py#L88)<br>[bno085.cpp:193](../imu_wireless/firmware/teensy_imu_wifi/bno085.cpp#L193)<br>[bno085.cpp:199](../imu_wireless/firmware/teensy_imu_wifi/bno085.cpp#L199) | code+data |
| `<IMU>_rv_new`<br>`<IMU>_mag_new` | 0 / 1 | flag | 1 = the rotation vector / the field sample of this IMU is new in this frame; 0 = the row repeats that IMU's last value. | per row | [teensy_imu_wifi.ino:927](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L927)<br>[link.py:82](../imu_wireless/host/link.py#L82) | code+data |

#### `events.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `pc_time_s` | float (4 decimals) | s, Unix epoch | PC clock of the event. For rows written by the recorder itself (start, stop, marker, link, imu_restart ...) the time the row was written; for gopro_*, emg_* and beep_* rows the PC time of that step (command sent, answer received, tone began). | PC clock | [recorder.py:207](../imu_wireless/host/recorder.py#L207)<br>[recorder.py:283](../imu_wireless/host/recorder.py#L283) | code+data |
| `frame` | int or empty | count | IMU frame at the event: the last recorded frame for the recorder's own rows; for gopro_*, emg_* and beep_* rows the newest frame that had arrived at that PC time. CAUTION: in rows from before the 'start' row this is the board's frame counter from before the recording (it restarts at 0 with the recording), so it is not a row of imu.csv: use t_us there. Empty when no frame was known (also with Record IMU off). | event | [server.py:1357](../imu_wireless/host/server.py#L1357)<br>[recorder.py:288](../imu_wireless/host/recorder.py#L288) | code+data |
| `t_us` | int or empty | us | Board clock (as imu.csv t_us, unwrapped) of that frame. Continuous across the start of the recording, so it places every event on the IMU time axis: IMU time [s] = (t_us - t_us of imu.csv's first row) / 1e6. Resolution: one frame (10 ms) plus the link delay of that frame. | board clock | [server.py:1100](../imu_wireless/host/server.py#L1100)<br>[recorder.py:289](../imu_wireless/host/recorder.py#L289) | code+data |
| `kind` | text | see the 'kind' rows below | Event type. | event | [recorder.py:283](../imu_wireless/host/recorder.py#L283) | code+data |
| `text` | text | free text | Detail of the event (camera name, delay in ms, SD file name, marker text, restart cause ...). | event | [recorder.py:290](../imu_wireless/host/recorder.py#L290) | code+data |
| `kind = start` | value of 'kind' |  | The recording began (the board confirmed 'S'); text = SD file name. With Record IMU off: when EMG / video were running. | event | [recorder.py:223](../imu_wireless/host/recorder.py#L223) | code+data |
| `kind = stop` | value of 'kind' |  | The recording was closed on the PC; frame / t_us = last recorded frame. text = a note when the board did not confirm the stop. | event | [recorder.py:328](../imu_wireless/host/recorder.py#L328) | code+data |
| `kind = marker` | value of 'kind' |  | Marker set by the operator in the GUI; text = its label. | event | [server.py:1559](../imu_wireless/host/server.py#L1559) | code+data |
| `kind = link` | value of 'kind' |  | The link to the board was lost or came back during the recording. | event | [server.py:358](../imu_wireless/host/server.py#L358) | code |
| `kind = jig_zero` | value of 'kind' |  | Written at the start when the &lt;IMU&gt;_j* columns are not valid for some IMUs (restarted after the jig alignment). | event | [server.py:1199](../imu_wireless/host/server.py#L1199) | code+data |
| `kind = imu_restart` | value of 'kind' |  | A row of the restart log during the recording, other than an IMU that came back with its heading: an IMU restarted (new heading), Teensy start, bus recovery, IMU reset cause, supply dip, radio link lost / back. text says which. | event | [server.py:935](../imu_wireless/host/server.py#L935) | code+data |
| `kind = imu_glitch` | value of 'kind' |  | An IMU was lost and came back without a reset (heading kept); text = IMU, cause, ms. | event | [server.py:935](../imu_wireless/host/server.py#L935) | code+data |
| `kind = beep_start`<br>`beep_stop` | value of 'kind' |  | When the GUI's start / stop tone began on the PC's speakers (browser's report; includes its estimate of the audio output latency). beep_stop is written after the IMU recording was closed. | event | [server.py:1343](../imu_wireless/host/server.py#L1343) | code+data |
| `kind = gopro_start_sent`<br>`gopro_start_ack`<br>`gopro_start_encoding` | value of 'kind' |  | Per camera (text = camera name): the shutter command was sent, the camera answered, the camera's state first showed 'encoding'. The first video frame lies between _sent and _encoding. | event | [server.py:1378](../imu_wireless/host/server.py#L1378) | code+data |
| `kind = gopro_stop_sent`<br>`gopro_stop_ack` | value of 'kind' |  | Per camera: stop command sent / answered (after the IMU recording was closed). | event | [server.py:1496](../imu_wireless/host/server.py#L1496) | code+data |
| `kind = gopro_start_error`<br>`gopro_stop_error` | value of 'kind' |  | A camera did not start / stop; text = camera and error. | event | [server.py:1380](../imu_wireless/host/server.py#L1380) | code+data |
| `kind = emg_start_sent`<br>`emg_start_ack`<br>`emg_start_first_data` | value of 'kind' |  | Trigno SDK: START command sent, answered, first EMG data block arrived. When the trial joined the live view's running stream, _sent and _ack are the times of that earlier START (they can be minutes before the trial). | event | [server.py:1239](../imu_wireless/host/server.py#L1239) | code+data |
| `kind = emg_stop_sent`<br>`emg_stop_ack` | value of 'kind' |  | Trigno SDK: STOP command sent / answered. Not written when the live view keeps the stream running (the file just ends: emg.json stop.t_detach). | event | [server.py:1485](../imu_wireless/host/server.py#L1485) | code+data |
| `kind = emg_start_error`<br>`emg_stop_error`<br>`emg_stop_trigger` | value of 'kind' |  | EMG did not start / stop, or the Trigno base stopped on its stop trigger input. | event | [server.py:1229](../imu_wireless/host/server.py#L1229)<br>[server.py:1490](../imu_wireless/host/server.py#L1490) | code |
| `kind = emg_normalization` | value of 'kind' |  | The participant's MVC / RVC references were copied into the trial (emg_normalization.json). | event | [server.py:1241](../imu_wireless/host/server.py#L1241) | code+data |

#### `spine_kinematics.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `frame` | int | count | Frame number of the source file (imu_filled.csv when there is one, else imu.csv); join key with imu.csv. | one row per source frame | [spine_export.py:236](../imu_wireless/host/spine_export.py#L236) | code+data |
| `t_s` | float (5 decimals) | s | (t_us - t_us of the first source row) / 1e6: seconds on the board clock from the first frame. | board clock | [spine_export.py:144](../imu_wireless/host/spine_export.py#L144) | code+data |
| `rel_<UP>_<LO>_qw`<br>`rel_<UP>_<LO>_qx`<br>`rel_<UP>_<LO>_qy`<br>`rel_<UP>_<LO>_qz` | float (6 decimals) | unit quaternion (w, x, y, z), w &gt;= 0 | Orientation of the upper sensor expressed in the lower sensor's frame, for adjacent sensors (T1-T7, T7-T12, T12-L3, L3-L5, L5-S2): conj(qa_lo) * qa_up, with qa = conj(offset) * q the jig-aligned quaternion (offset = spine_cal.json 'align'). Identity when the two sensors are parallel as they were in the jig; includes the standing posture. Empty without a jig alignment or where one of the two IMUs has ok = 0. | per frame | [spine_export.py:182](../imu_wireless/host/spine_export.py#L182)<br>[spine_export.py:163](../imu_wireless/host/spine_export.py#L163) | code+data |
| `<JOINT>_<UP>_<LO>_qw`<br>`<JOINT>_<UP>_<LO>_qx`<br>`<JOINT>_<UP>_<LO>_qy`<br>`<JOINT>_<UP>_<LO>_qz` | float (6 decimals) | unit quaternion (w, x, y, z) | Joint rotation since the still hold, in the body frame: conj(seg_lo) * seg_up, seg = conj(B) * qa * conj(q0) * B (q0 = still hold, B = body frame from the forward bend, both in spine_cal.json). Identity in the still hold. Joints of the six-sensor layout: ut T1-T7, lt T7-T12, ul T12-L3, ll L3-L5. Empty without q0 and B. | per frame | [spine_export.py:75](../imu_wireless/host/spine_export.py#L75)<br>[spine_export.py:80](../imu_wireless/host/spine_export.py#L80)<br>[spine_export.py:37](../imu_wireless/host/spine_export.py#L37) | code+data |
| `<JOINT>_<UP>_<LO>_flex_deg`<br>`<JOINT>_<UP>_<LO>_lat_deg`<br>`<JOINT>_<UP>_<LO>_axial_deg` | float (3 decimals) | deg | Intrinsic X-Y-Z Euler angles of that joint rotation, 0 in the still hold: flexion (about body X, + = forward), lateral bend (about Y, + = to the left), axial rotation (about Z, + = to the left). Body frame: X to the participant's left, Y posterior, Z up. | per frame | [spine_export.py:66](../imu_wireless/host/spine_export.py#L66)<br>[spine_export.py:249](../imu_wireless/host/spine_export.py#L249)<br>[spine_export.py:278](../imu_wireless/host/spine_export.py#L278) | code+data |
| `kyphosis_deg`<br>`lordosis_deg` | float (3 decimals) | deg | Sagittal angle between the T1 and T12 sensor surfaces (kyphosis, + = kyphotic) and between T12 and S2 (lordosis, + = lordotic), standing curvature included: flexion component of conj(qa_lo) * qa_up in the lower segment's body axes. Needs the jig alignment, q0 and B. | per frame | [spine_export.py:84](../imu_wireless/host/spine_export.py#L84)<br>[spine_export.py:41](../imu_wireless/host/spine_export.py#L41) | code+data |
| `kyphosis_delta_deg`<br>`lordosis_delta_deg` | float (3 decimals) | deg | Written instead of kyphosis_deg / lordosis_deg when the recording has no jig alignment: change of the angle from the still hold only. | per frame | [spine_export.py:207](../imu_wireless/host/spine_export.py#L207) | code+data |

#### `<emg>.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `sample` | int | count | Sample number in this file, 0 = first sample of the trial's file (when the trial joined the live view's running stream this is stream sample emg.json start.k0.emg). | EMG port rate (emg.json rates.emg_hz; 2000 Hz in 'fixed' rate mode) | [delsys.py:126](../imu_wireless/host/delsys.py#L126)<br>[delsys.py:160](../imu_wireless/host/delsys.py#L160) | code+data |
| `t_s` | float (6 decimals) | s | sample / fs with fs = the nominal port rate: seconds from sample 0 on the Trigno system's sample clock. Not a measured time: the PC time of sample 0 is only known as a window (emg.json sync.emg_t0_window). | EMG sample clock | [delsys.py:161](../imu_wireless/host/delsys.py#L161) | code+data |
| `<SENSOR>_emg` | float (float32 printed in full) | V | EMG of one Trigno sensor slot as delivered by the Trigno SDK EMG data port (float32), no filtering, scaling or offset removal on the PC. &lt;SENSOR&gt; = the name given to the slot in Settings (emg.json 'names'), else S&lt;slot&gt;. Unit: the SDK's channel unit, saved per sensor in emg.json sensors[].channels[].units ('V' in the checked recordings). In 'fixed' rate mode the Trigno Control Utility resamples the sensor's native rate (2148.148 Hz in the checked recordings) to 2000 Hz. | emg.json rates.emg_hz (2000 Hz fixed; native rate with rate_mode 'native') | [delsys.py:162](../imu_wireless/host/delsys.py#L162)<br>[delsys.py:9](../imu_wireless/host/delsys.py#L9)<br>[delsys.py:524](../imu_wireless/host/delsys.py#L524)<br>[mvc.py:249](../imu_wireless/host/mvc.py#L249) | code+data |

#### `<emg>_aux.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `sample`<br>`t_s` | int, float (6 decimals) | count, s | As &lt;emg&gt;.csv, for the AUX data port: t_s = sample / AUX rate. | emg.json rates.aux_hz (148.148 Hz fixed) | [delsys.py:131](../imu_wireless/host/delsys.py#L131) | code+data |
| `<SENSOR>_aux<N>` | float (float32 printed in full) | depends on the sensor mode | The 9 AUX channels of the slot as delivered by the Trigno SDK AUX data port. What they hold (accelerometer, gyroscope, orientation, nothing) depends on the sensor type and mode (emg.json sensors[].mode; SDK guide section 7); the unit of each channel is in emg.json sensors[].channels[].units. In the checked recordings the sensors ran in mode 40 (EMG only, no AUX channel) and every AUX value is 0. | emg.json rates.aux_hz | [delsys.py:11](../imu_wireless/host/delsys.py#L11)<br>[delsys.py:199](../imu_wireless/host/delsys.py#L199) | code+data |

#### `<emg>_timing.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `port` | text | emg / aux | Data port the block came from. | one row per received data block | [delsys.py:135](../imu_wireless/host/delsys.py#L135) | code+data |
| `pc_time_s` | float (6 decimals) | s, Unix epoch | PC clock when the block of samples arrived on the TCP socket. | PC clock | [delsys.py:165](../imu_wireless/host/delsys.py#L165) | code+data |
| `samples` | int | count | Number of samples of that port in the trial's file after this block (cumulative). With pc_time_s it gives the arrival time of every sample block, from which the sample rate on the PC clock and the latest possible time of sample 0 are computed. | cumulative | [delsys.py:165](../imu_wireless/host/delsys.py#L165)<br>[delsys.py:170](../imu_wireless/host/delsys.py#L170) | code+data |

#### `emg.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `source`<br>`host`<br>`sdk_version`<br>`base` | text / object |  | Where the data came from: Trigno SDK, host of the Trigno Control Utility, its protocol version, base station serial / firmware / trigger setting. |  | [delsys.py:952](../imu_wireless/host/delsys.py#L952) | code+data |
| `rates` | object | Hz, s | emg_hz / aux_hz = nominal port rates used for t_s; native = rates computed from the base's MAX SAMPLES / FRAME INTERVAL; frame_interval_s; backwards_compatibility, upsampling, endianness as the base reported them; rate_source. |  | [delsys.py:527](../imu_wireless/host/delsys.py#L527) | code+data |
| `sensors` | list (16 slots) |  | Per slot: slot, paired, active, type, mode, start_index, emg_channels, aux_channels, channels[] with each channel's native rate_hz and units as the SDK reports them. |  | [delsys.py:585](../imu_wireless/host/delsys.py#L585) | code+data |
| `names` | object |  | Slot number -&gt; name set in Settings (used as the column prefix). |  | [delsys.py:953](../imu_wireless/host/delsys.py#L953) | code+data |
| `files` | object |  | Names of this trial's EMG files: emg, aux, timing (null when not saved). |  | [delsys.py:122](../imu_wireless/host/delsys.py#L122) | code+data |
| `emg_slots`<br>`aux_slots` | list of int |  | Slots whose columns are in &lt;emg&gt;.csv / &lt;emg&gt;_aux.csv, in column order. |  | [delsys.py:953](../imu_wireless/host/delsys.py#L953) | code+data |
| `samples` | object | count | Samples written: emg, aux. |  | [delsys.py:955](../imu_wireless/host/delsys.py#L955) | code+data |
| `measured_on_pc_clock` | object | Hz | emg_hz / aux_hz measured from the block arrival times on the PC clock, skipping the first second. |  | [delsys.py:942](../imu_wireless/host/delsys.py#L942) | code+data |
| `start` | object | s, Unix epoch | t_start_sent, t_start_ack (START command and its answer), t_first_emg (first data block), reply, joined_live_stream, t_attach (when this trial's file began), k0 (stream sample number of the file's sample 0). |  | [delsys.py:887](../imu_wireless/host/delsys.py#L887) | code+data |
| `stop` | object | s, Unix epoch | t_stop_sent, t_stop_ack, reply; or t_detach + note when the live view kept the stream running. |  | [delsys.py:919](../imu_wireless/host/delsys.py#L919) | code+data |
| `stop_trigger` | bool |  | True when the base stopped on its stop trigger input. |  | [delsys.py:956](../imu_wireless/host/delsys.py#L956) | code+data |
| `sync.emg_t0_window` | [float, float] | s, Unix epoch | PC-clock window that contains the time EMG sample 0 of the file was taken: [START sent (+ k0 / fs), latest possible = min over blocks of arrival time - (samples - 1) / fs]. The EMG-to-PC alignment from time stamps alone is uncertain by the width of this window. |  | [delsys.py:958](../imu_wireless/host/delsys.py#L958)<br>[delsys.py:949](../imu_wireless/host/delsys.py#L949) | code+data |
| `sync.emg_t0_window_ms`<br>`sync.emg_t0_latest_after_ack_ms` | float | ms | Width of that window; distance of its upper end from the START answer. |  | [delsys.py:959](../imu_wireless/host/delsys.py#L959) | code+data |
| `sync.aux_t0_window`<br>`sync.file_start_in_stream`<br>`sync.clock`<br>`sync.note` | mixed |  | The same window for the AUX port; k0 again; the clock name; a note. |  | [delsys.py:962](../imu_wireless/host/delsys.py#L962) | code+data |

#### `mvc.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `kind`<br>`test`<br>`name`<br>`rep`<br>`trial`<br>`date`<br>`subject`<br>`created`<br>`t_created` | text / int / float | t_created: s, Unix epoch | Which repetition this is: kind MVC / RVC / REST, protocol test key and name, repetition number, folder name, when created. |  | [mvc.py:439](../imu_wireless/host/mvc.py#L439) | code+data |
| `protocol` | object | s | The protocol row used: key, kind, name, muscles, reps, hold_s, rest_s, note. |  | [mvc.py:55](../imu_wireless/host/mvc.py#L55) | code+data |
| `params` | object | s, % | Analysis settings: window_s (moving RMS window), pre_s, post_s, rvc_trim_s, spread_pct, manual. |  | [mvc.py:440](../imu_wireless/host/mvc.py#L440) | code+data |
| `cues` | object | s, Unix epoch | PC-clock times of the cues: ready (cued trials only), go, relax, end. With manual start / stop, go and relax are the operator's Start / Stop presses. |  | [mvc.py:517](../imu_wireless/host/mvc.py#L517) | code+data |
| `excluded`<br>`aborted`<br>`manual`<br>`error` | bool / text |  | excluded = left out of the references (set in the GUI, or aborted); aborted; manual = started / stopped by hand; error text when the recording or analysis failed. |  | [mvc.py:442](../imu_wireless/host/mvc.py#L442) | code+data |
| `imu` | text |  | Always 'not recorded (EMG-only normalization trial)'. |  | [mvc.py:442](../imu_wireless/host/mvc.py#L442) | code+data |
| `emg` | object |  | files, samples, t0_window_ms of the EMG recording of this repetition (details in its emg.json). |  | [mvc.py:519](../imu_wireless/host/mvc.py#L519) | code+data |
| `result.sensors.<SENSOR>.baseline_mV` | float or null | mV | RMS over the ready phase (0.5 s after it starts to 0.25 s before go); null for manual repetitions. |  | [mvc.py:244](../imu_wireless/host/mvc.py#L244) | code+data |
| `result.sensors.<SENSOR>.peak_mV` | float | mV | Largest RMS of a moving window of window_s (0.5 s) inside the hold (go .. relax). Signal: raw EMG with its mean over the file removed, no filter. |  | [mvc.py:245](../imu_wireless/host/mvc.py#L245) | code+data |
| `result.sensors.<SENSOR>.mean_mV` | float | mV | RMS over the hold without its first and last rvc_trim_s. |  | [mvc.py:246](../imu_wireless/host/mvc.py#L246) | code+data |
| `result.sensors.<SENSOR>.value_mV` | float | mV | The value used for the references: peak_mV for MVC, mean_mV for RVC and REST. |  | [mvc.py:248](../imu_wireless/host/mvc.py#L248) | code+data |
| `result.sensors.<SENSOR>.peak_at_s`<br>`.onset_s`<br>`.ratio` | float or null | s, s, ratio | Time of the peak window's start relative to go; onset (50 ms moving RMS passes half of peak) relative to go, cued trials only; value / baseline. |  | [mvc.py:251](../imu_wireless/host/mvc.py#L251) | code+data |
| `result.fs`<br>`result.t0`<br>`result.t0_source`<br>`result.t0_window_ms`<br>`result.covered_vs_go`<br>`result.params`<br>`result.processing` | mixed | Hz, s | EMG rate used; PC time taken for EMG sample 0 (the upper end of emg.json sync.emg_t0_window) and the window's width; first / last EMG sample relative to go; settings; processing text. |  | [mvc.py:255](../imu_wireless/host/mvc.py#L255) | code+data |

#### `normalization.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `created`<br>`params`<br>`n_trials`<br>`method` | mixed |  | When written, analysis settings, number of repetitions used, method text with its literature sources. |  | [mvc.py:307](../imu_wireless/host/mvc.py#L307) | code+data |
| `sensors.<SENSOR>.mvc_mV`<br>`.mvc_from` | float, object | mV | MVC reference: the largest value_mV over all included MVC repetitions of all MVC tests; mvc_from = the test, rep and folder it came from. |  | [mvc.py:290](../imu_wireless/host/mvc.py#L290) | code+data |
| `sensors.<SENSOR>.rvc.<TEST>.mean_mV`<br>`.n` | float, int | mV | RVC reference per RVC test: mean of value_mV over its included repetitions, and their number. |  | [mvc.py:296](../imu_wireless/host/mvc.py#L296) | code+data |
| `sensors.<SENSOR>.rest_mV`<br>`.rest_n` | float or null, int | mV | Resting baseline: mean of value_mV over the included REST recordings. |  | [mvc.py:298](../imu_wireless/host/mvc.py#L298) | code+data |
| `sensors.<SENSOR>.spread_pct.<KIND>:<TEST>` | float | % | (max - min) / max of value_mV over the included repetitions of that test. |  | [mvc.py:302](../imu_wireless/host/mvc.py#L302) | code+data |
| `tests`<br>`flags` | object, list |  | tests: per '&lt;KIND&gt;:&lt;TEST&gt;' its kind, test, name and the repetition numbers used. flags: sensor / test pairs whose spread_pct is above params.spread_pct. |  | [mvc.py:305](../imu_wireless/host/mvc.py#L305) | code+data |

#### `emg_normalization.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `(same keys as normalization.json)` | object |  | Copy of the participant's normalization.json inside every task trial that has EMG; rewritten in all of them whenever the references change. |  | [mvc.py:336](../imu_wireless/host/mvc.py#L336)<br>[mvc.py:602](../imu_wireless/host/mvc.py#L602) | code+data |

#### `normalization.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `sensor` | text |  | Sensor name (the &lt;SENSOR&gt; of the EMG columns). One row per sensor. |  | [mvc.py:326](../imu_wireless/host/mvc.py#L326) | code+data |
| `mvc_mV` | float | mV | MVC reference (normalization.json sensors.&lt;SENSOR&gt;.mvc_mV). |  | [mvc.py:329](../imu_wireless/host/mvc.py#L329) | code+data |
| `mvc_test`<br>`mvc_rep` | text, int |  | Test key and repetition the MVC reference came from. |  | [mvc.py:329](../imu_wireless/host/mvc.py#L329) | code+data |
| `rvc_<TEST>_mV` | float | mV | RVC reference of that RVC test (mean over its repetitions). |  | [mvc.py:330](../imu_wireless/host/mvc.py#L330) | code+data |
| `rest_mV` | float | mV | Resting baseline. |  | [mvc.py:331](../imu_wireless/host/mvc.py#L331) | code+data |

#### `session.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `date`<br>`subject`<br>`task`<br>`task_name`<br>`trial`<br>`name`<br>`note`<br>`operator`<br>`created` | text / int |  | What was recorded: date id (yymmdd), subject id, task key and name, trial number, folder name, note, operator, local time the folder was created. |  | [server.py:1156](../imu_wireless/host/server.py#L1156)<br>[recorder.py:169](../imu_wireless/host/recorder.py#L169) | code+data |
| `imus` | list of text |  | IMU names in the column order of imu.csv (the IMUs in use). |  | [recorder.py:169](../imu_wireless/host/recorder.py#L169) | code+data |
| `excluded_imus` | list of text |  | IMUs on the board that were left out in the Connection check: no columns in imu.csv, still in the SD copy. |  | [server.py:1175](../imu_wireless/host/server.py#L1175) | code+data |
| `imu_recording` | bool |  | False = recorded with Record IMU off: no imu.csv, only events, EMG and / or video. |  | [server.py:1158](../imu_wireless/host/server.py#L1158) | code+data |
| `extras`<br>`extras_hz` | bool, float | Hz | Accelerometer + gyroscope columns recorded, and their sample rate as the board reports it (1e6 / extras_us). |  | [server.py:1161](../imu_wireless/host/server.py#L1161) | code+data |
| `frame_us` | text | us | Frame period reported by the board. |  | [server.py:1169](../imu_wireless/host/server.py#L1169) | code+data |
| `board` | object |  | The Teensy's '@info' line as text values: fw, ver (firmware version), frame_us, report_us, extras_us, npods, pods (name:bus+channel:address:state), sd, i2c, mag_us and capability flags. |  | [server.py:1168](../imu_wireless/host/server.py#L1168)<br>[teensy_imu_wifi.ino:359](../imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino#L359) | code+data |
| `bridge`<br>`dongle`<br>`link` | object, object, text |  | State of the ESP32 bridge and (with the USB dongle) of the dongle at the start: names, versions, radio channel, RSSI and packet counters; link = kind and address used. |  | [server.py:1166](../imu_wireless/host/server.py#L1166) | code+data |
| `magnetometer` | object or null | Hz | Set when the magnetometer comparison ran: rate_hz, file ('mag.csv'), note. |  | [server.py:1182](../imu_wireless/host/server.py#L1182) | code+data |
| `jig_zero` | object or null |  | About the &lt;IMU&gt;_j* columns: columns (formula), alignment_when, imus, valid (false when an IMU restarted after the alignment), restarted_since. |  | [recorder.py:179](../imu_wireless/host/recorder.py#L179)<br>[server.py:1194](../imu_wireless/host/server.py#L1194) | code+data |
| `gopro` | object |  | Per camera: serial, model, ok, settings (resolution, frame rate, lens, HyperSmooth), error. |  | [server.py:1217](../imu_wireless/host/server.py#L1217) | code+data |
| `emg` | object |  | source, host, rates (as emg.json), sensors (active slots). |  | [server.py:1242](../imu_wireless/host/server.py#L1242) | code+data |
| `app_version` | text |  | Version of the GUI server. |  | [server.py:1170](../imu_wireless/host/server.py#L1170) | code+data |

#### `summary.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `name`<br>`imus`<br>`stopped`<br>`markers` | text / list / int |  | Folder name, IMU names, local time of the stop, number of markers. |  | [recorder.py:306](../imu_wireless/host/recorder.py#L306) | code+data |
| `frames`<br>`missing`<br>`expected`<br>`missing_pct`<br>`gaps` | int, int, int, float, list | count, % | Frames written to imu.csv; frames missing over the link; last frame number + 1; missing / expected; gaps = [first missing frame, count] (first 200). |  | [recorder.py:308](../imu_wireless/host/recorder.py#L308) | code+data |
| `duration_s`<br>`rate_hz` | float | s, Hz | Board time from the first to the last recorded frame; (frames + missing - 1) / duration. With Record IMU off: PC time between start and stop. |  | [recorder.py:302](../imu_wireless/host/recorder.py#L302) | code+data |
| `rates_hz.<IMU>.quat`<br>`.acc`<br>`.gyr`<br>`.rv` | float | Hz | New samples per second that arrived over the link, per IMU: quaternions (fresh = 1), accelerometer, gyroscope, rotation vector (with the magnetometer comparison). |  | [recorder.py:311](../imu_wireless/host/recorder.py#L311) | code+data |
| `sd_file` | text or null |  | Name of this recording's file on the Teensy's SD card (TRIALnnn.CSV). |  | [recorder.py:310](../imu_wireless/host/recorder.py#L310) | code+data |
| `mag_rows` | int | count | Rows written to mag.csv. |  | [recorder.py:316](../imu_wireless/host/recorder.py#L316) | code+data |
| `board_frames`<br>`board_missed` | int | count | From the board's answer to the stop: frames it made in this recording, timer ticks it missed. |  | [server.py:1454](../imu_wireless/host/server.py#L1454) | code+data |
| `link_drops`<br>`radio`<br>`stop_note`<br>`error`<br>`imu_recording` | int, object, text, text, bool |  | Link drops since the server started; the dongle's packet counters over this recording; a note when the stop was not confirmed; why a recording was abandoned; false with Record IMU off. |  | [server.py:1474](../imu_wireless/host/server.py#L1474)<br>[server.py:1441](../imu_wireless/host/server.py#L1441) | code+data |
| `sd_check` | object |  | Comparison of the SD copy with imu.csv: overlap (frames in both), t_mismatch, q_mismatch, q_max_diff, sd_first, sd_last, sd_gaps, match. |  | [recorder.py:381](../imu_wireless/host/recorder.py#L381) | code+data |
| `filled` | object | count | Result of the gap filling: from_sd (frames taken from the SD copy), still_missing, sd_frames, check. |  | [recorder.py:446](../imu_wireless/host/recorder.py#L446) | code+data |
| `sensor_correction` | object |  | Written by sensor_correction.py: file, info, calibration, frame, imus, not_corrected, accel_not_corrected. |  | [sensor_correction.py:288](../imu_wireless/host/sensor_correction.py#L288) | code |

#### `session_record.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `format`<br>`saved`<br>`date`<br>`subject` | int / text |  | Record format (1), local time saved, date id and subject id (from the folder names). |  | [recorder.py:79](../imu_wireless/host/recorder.py#L79) | code+data |
| `session` | object |  | Session form of step 2 as the GUI sent it, plus 'saved'. Its keys are the GUI form's fields. |  | [recorder.py:72](../imu_wireless/host/recorder.py#L72) | code+data |
| `participant` | object | cm, kg, years ... | Participant form of step 2 plus 'saved'. PERSONAL DATA (name, age, sex, height_cm, weight_kg, bmi, group, notes ...): keep it out of shared copies. The known keys are the columns of data/participants.xlsx. |  | [participants.py:27](../imu_wireless/host/participants.py#L27)<br>[recorder.py:72](../imu_wireless/host/recorder.py#L72) | code+data |

#### `jig_alignment.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `when`<br>`saved`<br>`seconds`<br>`reference`<br>`quat_mode`<br>`note`<br>`ok` | text / number / bool | when: ISO 8601 UTC; saved: local time | Time of the capture, its length, the reference IMU, 'game' (game rotation vector), a note, and ok = every IMU was still (&lt; 1.5 deg) and within 3 deg tilt of the reference. |  | [app.js:1724](../imu_wireless/host/static/app.js#L1724)<br>[app.js:1736](../imu_wireless/host/static/app.js#L1736) | code+data |
| `imus.<IMU>.q_mean` | [w, x, y, z] | unit quaternion | Mean game rotation vector of the IMU while all IMUs sat in the jig in the same orientation. Used for the &lt;IMU&gt;_j* columns of imu.csv. |  | [app.js:1732](../imu_wireless/host/static/app.js#L1732) | code+data |
| `imus.<IMU>.q_world_offset` | [w, x, y, z] | unit quaternion, w &gt;= 0 | q_mean * conj(q_mean of the reference IMU): rotation from the reference IMU's world frame to this IMU's world frame. qa = conj(q_world_offset) * q puts the IMU in the reference IMU's world frame; this is what 'align' in spine_cal.json starts from. |  | [app.js:1731](../imu_wireless/host/static/app.js#L1731) | code+data |
| `imus.<IMU>.samples`<br>`.roll_deg`<br>`.pitch_deg`<br>`.yaw_deg`<br>`.still_max_deg`<br>`.gyro_rms_dps`<br>`.angle_to_ref_deg`<br>`.tilt_to_ref_deg`<br>`.heading_to_ref_deg` | number | count, deg | Quality figures of the capture: samples used, Euler angles of q_mean, largest deviation from the mean during the capture, angle / tilt to the reference IMU, yaw of q_world_offset. gyro_rms_dps is always null. |  | [app.js:1733](../imu_wireless/host/static/app.js#L1733) | code+data |

#### `spine_cal.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `q0.<IMU>` | [w, x, y, z] | unit quaternion | Still hold: mean jig-aligned quaternion of each IMU over the stillest 3 s of the still-hold recording (the neutral standing posture). Joint angles are 0 here. |  | [server.py:2190](../imu_wireless/host/server.py#L2190) | code+data |
| `B` | [w, x, y, z] or null | unit quaternion | Body frame from the forward bend: world frame to body frame (X = participant's left = forward-bend axis, Y posterior, Z up). |  | [server.py:2207](../imu_wireless/host/server.py#L2207) | code+data |
| `align.<IMU>` | [w, x, y, z] | unit quaternion | Heading offset per IMU: qa = conj(align) * q is the jig-aligned quaternion used for every angle. Starts as jig_alignment.json q_world_offset; replaced for an IMU whose heading was restored after a restart. |  | [spine_export.py:163](../imu_wireless/host/spine_export.py#L163)<br>[server.py:2231](../imu_wireless/host/server.py#L2231) | code+data |
| `align_when`<br>`align_when_imu.<IMU>` | text | ISO 8601 UTC | Time of the jig alignment the offsets came from; per IMU the time its offset was last replaced. |  | [server.py:2232](../imu_wireless/host/server.py#L2232) | code+data |
| `when` | text | ISO 8601 UTC | End of the still-hold recording. |  | [server.py:2189](../imu_wireless/host/server.py#L2189) | code+data |
| `source` | object | s, deg | Recordings used: still, still_window_s, still_moved_deg, bend, bend_peak_deg, bend_twist_deg. |  | [server.py:2191](../imu_wireless/host/server.py#L2191) | code+data |
| `map` | object |  | Spine level -&gt; IMU name worn there. |  | [server.py:2192](../imu_wireless/host/server.py#L2192) | code+data |
| `jig_lost`<br>`heading_standing` | list of text |  | jig_lost: IMUs whose heading could not be restored (jig alignment needed again). heading_standing: IMUs whose heading was taken from the standing posture instead of the jig. |  | [server.py:2187](../imu_wireless/host/server.py#L2187) | code+data |
| `rezero` | list | deg | One entry per heading re-zero after a restart: when, rel (recording used), imus (per IMU role, heading_deg ...), ok, tilt_mismatch_deg. |  | [server.py:2233](../imu_wireless/host/server.py#L2233) | code+data |
| `align_before_rezero.<IMU>`<br>`align_after_restart.<IMU>` | object |  | In a trial's copy only. align_before_rezero: the offset that was replaced. align_after_restart: {pc_s, align} = the IMU restarted during this trial; the new offset applies from that PC time on. |  | [server.py:2450](../imu_wireless/host/server.py#L2450)<br>[server.py:2446](../imu_wireless/host/server.py#L2446) | code+data |
| `height_cm` | number | cm | Participant's height as the GUI sent it with the calibration (used by the spine view). |  | [server.py:2114](../imu_wireless/host/server.py#L2114) | data |

#### `spine_kinematics.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `format`<br>`file`<br>`source`<br>`frames`<br>`written`<br>`written_by`<br>`layout`<br>`segment_to_imu`<br>`conventions`<br>`columns`<br>`calibration`<br>`differences_from_review_page`<br>`notes` | mixed |  | Sidecar of spine_kinematics.csv: the source file used, the sensor layout, the conventions (quaternion, body frame, Euler order), a description of every column, and the calibration values used (B, q0, align, align_after_restart). |  | [spine_export.py:229](../imu_wireless/host/spine_export.py#L229) | code+data |

#### `mag_compare.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `version`<br>`source`<br>`duration_s`<br>`window_s`<br>`still_deg`<br>`reference`<br>`notes` | mixed | s, deg | Settings of the comparison and the data sheet figures quoted for scale. |  | [mag_compare.py:320](../imu_wireless/host/mag_compare.py#L320)<br>[mag_compare.py:43](../imu_wireless/host/mag_compare.py#L43) | code+data |
| `imus.<IMU>` | object | deg, uT, Hz | Per IMU: delta = heading of the rotation vector's world frame against the game rotation vector's (range_deg, rms_deg, max_abs_deg, delta_start_deg, end_minus_start_deg), samples, rate_hz, tilt_mismatch_deg, field_uT (mean, min, max, sd), rv_accuracy / mag_accuracy (counts per status 0..3), rv_err_deg. |  | [mag_compare.py:9](../imu_wireless/host/mag_compare.py#L9) | code+data |
| `pairs[]` | list of object | deg | Per neighbouring pair: change of the heading difference between the two methods (range_deg, rms_deg, max_abs_deg, end_minus_start_deg), return (game_deg, rv_deg, still_start, still_end), rel_max (game_deg, rv_deg). |  | [mag_compare.py:306](../imu_wireless/host/mag_compare.py#L306) | code+data |
| `series.delta.<IMU>`<br>`series.dd.<PAIR>` | object | s, deg | Thinned time series for the Review plot: t (s from the first frame) and deg. |  | [mag_compare.py:314](../imu_wireless/host/mag_compare.py#L314) | code+data |

#### `video/video.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `note` | text |  | Says that the times are PC Unix seconds. |  | [gopro.py:717](../imu_wireless/host/gopro.py#L717) | code+data |
| `start.<CAM>` | object | s, Unix epoch | Per camera: ip, serial, model, settings, t_send_unix (shutter command sent), t_ack_unix (answered), t_encoding_unix (state first showed encoding), ok, error. |  | [server.py:1215](../imu_wireless/host/server.py#L1215) | code+data |
| `stop.<CAM>` | object | s, Unix epoch | Per camera: t_send_unix, t_ack_unix, ok. |  | [server.py:1496](../imu_wireless/host/server.py#L1496) | code+data |
| `files.<CAM>[]` | list of object |  | The trial's video files: file (name in video/), sd_path (path on the camera's card), state ('on card' until copied) and size when copied. |  | [gopro.py:707](../imu_wireless/host/gopro.py#L707) | code+data |

#### `video/<trial>_<CAM>.mp4`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `(video)` | MP4 |  | The camera's own file, unchanged (_chNN per chapter for long takes). video/h264/ holds an H.264 copy made for the Review player only. | camera clock; offset to IMU time from events.csv or a sync tap | [gopro.py:767](../imu_wireless/host/gopro.py#L767) | code+data |

#### `video/sync_tap.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `cam`<br>`imu`<br>`video_tap_s`<br>`imu_tap_s`<br>`tap_peak_ms2`<br>`offset_s`<br>`window_s`<br>`error_ms`<br>`meaning` | mixed | s, m/s^2, ms | Written by tools/gopro_sync.py from a tap seen by an IMU and the camera: video time + offset_s = IMU time (s from the first frame of imu.csv); window_s = where the time stamps alone put video time 0. |  | [gopro_sync.py:97](../imu_wireless/tools/gopro_sync.py#L97) | code |

#### `video/sync.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `<CAM>.offset_s`<br>`<CAM>.source` | float, text | s | Video-to-IMU offset set by hand in Review (same meaning as sync_tap.json offset_s). |  | [server.py:2849](../imu_wireless/host/server.py#L2849) | code |

#### `emg_sync_tap.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `imu`<br>`slot`<br>`tap_imu_s`<br>`tap_emg_s`<br>`imu_peak_ms2`<br>`emg_peak`<br>`offset_s`<br>`window_s`<br>`error_ms`<br>`meaning` | mixed | s, m/s^2, ms | Written by tools/emg_sync.py from a tap seen by an IMU and a Trigno sensor's accelerometer: EMG t_s + offset_s = IMU time (s from the first frame of imu.csv). |  | [emg_sync.py:96](../imu_wireless/tools/emg_sync.py#L96) | code |

#### `imu_corrected.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `(all source columns)` | as the source |  | Every column of imu_filled.csv (or imu.csv), unchanged. | as imu.csv | [sensor_correction.py:257](../imu_wireless/host/sensor_correction.py#L257) | code |
| `<IMU>_ax_c`<br>`<IMU>_ay_c`<br>`<IMU>_az_c` | float (4 decimals) | m/s^2 | Accelerometer after the six-face jig calibration: K (a - b) in sensor axes (bias, scale, cross-axis), or R K (a - b) in jig axes with --frame jig. Empty when the held-out check did not show an improvement for that IMU. | as the source | [sensor_correction.py:252](../imu_wireless/host/sensor_correction.py#L252)<br>[sensor_correction.py:12](../imu_wireless/host/sensor_correction.py#L12) | code |
| `<IMU>_gx_c`<br>`<IMU>_gy_c`<br>`<IMU>_gz_c` | float (5 decimals) | rad/s | Gyroscope with the jig calibration's bias removed (w - b_g). | as the source | [sensor_correction.py:15](../imu_wireless/host/sensor_correction.py#L15) | code |

#### `imu_corrected.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `kind`<br>`created`<br>`frame`<br>`source_csv`<br>`source_sha256`<br>`output_csv`<br>`rows`<br>`columns`<br>`calibration`<br>`equations`<br>`imus`<br>`imus_not_corrected`<br>`accel_not_corrected`<br>`not_corrected` | mixed |  | Which calibration was used (path, SHA-256, time, hours from the recording), the equations, the parameters applied per IMU and what was left uncorrected. |  | [sensor_correction.py:269](../imu_wireless/host/sensor_correction.py#L269) | code |

#### `jig_calibration.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `pod`<br>`label` | text |  | IMU name and board label. One row per IMU; written into a six-face jig recording (&lt;subject&gt;_jigcal_trialNN) by jig_calibration.py. |  | [jig_calibration.py:434](../imu_wireless/host/jig_calibration.py#L434) | code |
| `gyro_bias_x_dps`<br>`gyro_bias_y_dps`<br>`gyro_bias_z_dps` | float | deg/s | Gyroscope bias: mean gyroscope reading over the still parts. |  | [jig_calibration.py:434](../imu_wireless/host/jig_calibration.py#L434) | code |
| `acc_bias_x_ms2`<br>`acc_bias_y_ms2`<br>`acc_bias_z_ms2` | float | m/s^2 | Accelerometer bias b of the fit C (a - b) = f_jig. |  | [jig_calibration.py:435](../imu_wireless/host/jig_calibration.py#L435) | code |
| `scale_err_x_pct`<br>`scale_err_y_pct`<br>`scale_err_z_pct`<br>`cross_axis_pct` | float | % | Accelerometer scale error per axis and the largest cross-axis term. |  | [jig_calibration.py:436](../imu_wireless/host/jig_calibration.py#L436) | code |
| `misalignment_deg`<br>`residual_rms_ms2` | float | deg, m/s^2 | Angle between the sensor axes and the jig axes; RMS residual of the fit. |  | [jig_calibration.py:437](../imu_wireless/host/jig_calibration.py#L437) | code |

#### `jig_calibration.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `(result of the six-face fit)` | object |  | Full result of jig_calibration.py: recordings used, gravity_ms2, poses found, per IMU the gyroscope bias / noise and the accelerometer fit (bias, K, R, residuals), ok and problems. |  | [jig_calibration.py:430](../imu_wireless/host/jig_calibration.py#L430) | code |

#### `data/imu_restart_log.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `time`<br>`pc_time_s` | text, float (3 decimals) | local time, s Unix epoch | When the GUI server saw the event (the PC clock). | one row per event, PC clock | [server.py:81](../imu_wireless/host/server.py#L81) | code+data |
| `kind` | text |  | imu_lost, imu_back (came back without a reset), imu_restart (new heading), imu_cause (the BNO085's own reset cause), teensy_boot, bus (bus recovery), vdip (supply dip), radio (link lost / back). | one row per event, PC clock | [server.py:763](../imu_wireless/host/server.py#L763) | code+data |
| `target`<br>`cause` | text |  | IMU name, bus, 'Teensy' or 'link'; why it was lost (i2c, silent, selfreset, boot) or the cause text. | one row per event, PC clock | [server.py:896](../imu_wireless/host/server.py#L896) | code+data |
| `heading_kept` | 0 / 1 or empty | flag | 1 = the IMU came back without a reset, so its heading is unchanged; 0 = it restarted (new heading). | one row per event, PC clock | [server.py:922](../imu_wireless/host/server.py#L922) | code+data |
| `reset_by`<br>`down_ms`<br>`note` | text, int, text | ms | Who reset it (none, self, host, unknown), how long it was away, free text (for teensy_boot: the decoded reset cause register). | one row per event, PC clock | [server.py:897](../imu_wireless/host/server.py#L897) | code+data |
| `recording` | text |  | Recording running at that time (path under data/), else empty. | one row per event, PC clock | [server.py:898](../imu_wireless/host/server.py#L898) | code+data |
| `i2c_err_a`<br>`i2c_err_b`<br>`link`<br>`fw`<br>`i2c_khz` | int, int, text, text, int | count, kHz | I2C error counters of bus A / B from the board's status line, link kind, firmware version, I2C clock. | one row per event, PC clock | [server.py:900](../imu_wireless/host/server.py#L900) | code+data |
| `incident` | text (HHMMSS) |  | Rows less than 3 s after the row before share one incident id (the time of its first row). | one row per event, PC clock | [server.py:85](../imu_wireless/host/server.py#L85) | code+data |
| `nomux`<br>`noimu`<br>`i2c_errs_down` | int | count | While the IMU was away: looks at which the mux did not answer, looks at which the mux answered but the IMU did not, I2C errors (firmware 2.7). | one row per event, PC clock | [server.py:902](../imu_wireless/host/server.py#L902) | code+data |
| `imu_reset_cause` | int | code | The BNO085's own reset cause (SH-2 Product ID Response): 1 power-on, 2 internal, 3 watchdog, 4 RST pin, 5 other. | one row per event, PC clock | [server.py:796](../imu_wireless/host/server.py#L796) | code+data |
| `vmin_a_mv`<br>`vmin_b_mv`<br>`dip_min_mv`<br>`dip_ms` | int | mV, ms | Lowest supply voltage seen recently at mux A / B (optional monitor wires; empty without them); depth and length of a supply dip (kind vdip). | one row per event, PC clock | [server.py:904](../imu_wireless/host/server.py#L904) | code+data |
| `teensy_up_s`<br>`radio_rssi`<br>`cal_phase` | int, int, text | s, dBm | Teensy uptime, dongle RSSI, and where the calibration stood: no_jig, jig-&gt;still, calibrated, recording. | one row per event, PC clock | [server.py:823](../imu_wireless/host/server.py#L823) | code+data |

#### `data/imu_starts.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `<IMU>` | float | s, Unix epoch | PC time of each IMU's last start that cost its heading. Compared with the calibration times to decide whether a calibration is still valid. |  | [server.py:748](../imu_wireless/host/server.py#L748) | code+data |

#### `data/link_tests/<time>.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `time`<br>`label`<br>`seconds`<br>`link`<br>`extras`<br>`frame_hz`<br>`frames`<br>`delay`<br>`ping`<br>`throughput_kbit_s`<br>`pc`<br>`board`<br>`radio` | mixed | ms, %, kbit/s | Result of a link test (Connection check): frames received / lost, arrival delay percentiles and clock drift, ping times, packet counters of PC, board and radio. |  | [linktest.py:183](../imu_wireless/host/linktest.py#L183) | code+data |

#### `data/participants.xlsx`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `(one row per subject)` | xlsx |  | All participants in one sheet; columns = the participant form's fields. PERSONAL DATA. |  | [participants.py:24](../imu_wireless/host/participants.py#L24) | code+data |

#### `data/session_info_last.json, data/spine_cal_last.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `(copies)` | object |  | The last saved session form and the last saved spine calibration, used by the GUI to prefill; not part of any recording. |  | [server.py:2125](../imu_wireless/host/server.py#L2125) | code+data |

### 6.2 IMU DAQ, wired (`data/`)

#### `imu.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `frame` | int | count | Frame number sent by the board. The counter restarts at 0 when a recording starts; a jump = frames that did not arrive (summary.json missing_frames). With the SYNC line, DAQ pulse k is frame k. | frame period = session.json firmware.frame_us | [session.py:105](../host/session.py#L105)<br>[imu_daq.ino:29](../firmware/imu_daq/imu_daq.ino#L29)<br>[imu_daq.ino:30](../firmware/imu_daq/imu_daq.ino#L30) | code+data |
| `t_us` | int | us | Board clock (micros) at the frame tick = the rising edge of that frame's SYNC pulse. Zero = board power-up. The 32-bit counter of the board is continued by the PC, so the column does not wrap. | board clock | [session.py:7](../host/session.py#L7)<br>[imu_daq.ino:47](../firmware/imu_daq/imu_daq.ino#L47)<br>[teensy_spine_imu.ino:25](../firmware/teensy_spine_imu/teensy_spine_imu.ino#L25) | code+data |
| `<IMU>_ok`<br>`<IMU>_fresh` | int 0 / 1 | flag | ok: the IMU was found and is running. fresh: this frame carries a quaternion that is new since the previous frame; 0 = the previous value is repeated. &lt;IMU&gt; is the IMU name of that recording (session.json firmware.pods). | every frame | [session.py:107](../host/session.py#L107)<br>[session.py:341](../host/session.py#L341)<br>[imu_daq.ino:46](../firmware/imu_daq/imu_daq.ino#L46) | code+data |
| `<IMU>_w`<br>`<IMU>_x`<br>`<IMU>_y`<br>`<IMU>_z` | float (5 decimals) | unit quaternion | Orientation quaternion of the BNO08x, w first: game rotation vector (accelerometer + gyroscope, relative heading) unless session.json orientation_mode is 'rv' (rotation vector, with magnetometer). The direction of the rotation (sensor to world) was checked on wireless data only, not again on wired recordings. | new value when &lt;IMU&gt;_fresh = 1 | [session.py:107](../host/session.py#L107)<br>[server.py:553](../host/server.py#L553)<br>[imu_daq.ino:34](../firmware/imu_daq/imu_daq.ino#L34) | code+data |
| `<IMU>_age_us` | int | us | Only with the SID Lab brace firmware (teensy_spine_imu) or a recording made through the DAQ data line: how old that IMU's quaternion was at the frame edge. These recordings have no accelerometer / gyroscope / magnetometer columns. | every frame | [session.py:111](../host/session.py#L111)<br>[teensy_spine_imu.ino:25](../firmware/teensy_spine_imu/teensy_spine_imu.ino#L25) | code+data |
| `<IMU>_acc_new`<br>`<IMU>_gyr_new`<br>`<IMU>_mag_new` | int 0 / 1 | flag | Only when the firmware reports sensors (session.json firmware.sensors contains 'acc'): 1 = that sensor delivered a new sample since the previous frame. The value columns repeat the last sample otherwise. | every frame | [session.py:81](../host/session.py#L81)<br>[imu_daq.ino:49](../firmware/imu_daq/imu_daq.ino#L49)<br>[server.py:555](../host/server.py#L555) | code+data |
| `<IMU>_ax`<br>`<IMU>_ay`<br>`<IMU>_az` | float (4 decimals) | m/s^2 | Calibrated accelerometer of the BNO08x in sensor axes, gravity included. | new value when &lt;IMU&gt;_acc_new = 1 (firmware.sensor_ms) | [session.py:81](../host/session.py#L81)<br>[imu_daq.ino:39](../firmware/imu_daq/imu_daq.ino#L39)<br>[imu_daq.ino:392](../firmware/imu_daq/imu_daq.ino#L392) | code+data |
| `<IMU>_gx`<br>`<IMU>_gy`<br>`<IMU>_gz` | float (4 decimals) | rad/s | Calibrated gyroscope of the BNO08x in sensor axes. | new value when &lt;IMU&gt;_gyr_new = 1 (firmware.sensor_ms) | [session.py:81](../host/session.py#L81)<br>[imu_daq.ino:40](../firmware/imu_daq/imu_daq.ino#L40)<br>[imu_daq.ino:392](../firmware/imu_daq/imu_daq.ino#L392) | code+data |
| `<IMU>_mx`<br>`<IMU>_my`<br>`<IMU>_mz`<br>`<IMU>_mag_acc` | float (2 decimals); mag_acc int 0-3 | uT; mag_acc: status | Calibrated magnetometer of the BNO08x in sensor axes and its calibration status (0 to 3, 3 = best). | new value when &lt;IMU&gt;_mag_new = 1 (firmware.mag_ms) | [session.py:81](../host/session.py#L81)<br>[imu_daq.ino:41](../firmware/imu_daq/imu_daq.ino#L41)<br>[imu_daq.ino:49](../firmware/imu_daq/imu_daq.ino#L49) | code+data |

#### `imu_synced.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `(all imu.csv columns)` |  |  | imu.csv with the two time columns below inserted after t_us. This is the file to analyse. |  | [session.py:381](../host/session.py#L381) | code+data |
| `pc_unix_s` | float (6 decimals) | s, Unix epoch | PC clock time of the frame: a + b * t_us, the line fitted through the ping round trips of this recording (clock_sync.csv; fit quality in summary.json clock_sync). Missing when the recording has no pings. | PC clock | [session.py:362](../host/session.py#L362)<br>[clocksync.py:6](../host/clocksync.py#L6) | code+data |
| `daq_time_s` | float (6 decimals) | s | NI-DAQ time of the frame's SYNC edge, counted from the first DAQ sample: the same clock as emg.csv daq_time_s. Empty for a frame without a pulse; the column is missing when no DAQ was recorded or no pulse could be matched (summary.json daq_sync). | DAQ sample clock (daq_meta.json rate_hz) | [session.py:375](../host/session.py#L375)<br>[daq.py:325](../host/daq.py#L325)<br>[sidlab_link.py:245](../host/sidlab_link.py#L245) | code+data |

#### `imu_live.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `(all imu.csv columns)` |  |  | Only when the Teensy SD copy was used: the frames (and samples) as they arrived over USB, kept under this name after imu.csv / imu_samples.csv were written again from the SD file. |  | [session.py:232](../host/session.py#L232) | code+data |

#### `imu_sd.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `F` | text |  | The file copied from the Teensy SD card, as written by the firmware: every frame line starts with the letter F (sample lines start with S). |  | [server.py:714](../host/server.py#L714)<br>[teensy_spine_imu.ino:380](../firmware/teensy_spine_imu/teensy_spine_imu.ino#L380) | code+data |
| `(all imu.csv columns)` |  |  | Same columns as imu.csv. t_us is the board's 32-bit counter as written on the card (not continued past a wrap). |  | [teensy_spine_imu.ino:380](../firmware/teensy_spine_imu/teensy_spine_imu.ino#L380)<br>[session.py:220](../host/session.py#L220) | code+data |

#### `imu_samples.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `t_us`<br>`pod`<br>`sensor` | int; text; text | us | One row per sensor sample (firmware that sends S lines): board time of the sample, IMU name, sensor (quat, acc, gyr, mag). | one row per sample | [session.py:186](../host/session.py#L186)<br>[session.py:176](../host/session.py#L176) | code+data |
| `seq`<br>`status` | int 0-255; int | count; status | seq: the IMU's 8-bit sequence number of that report; a gap = samples the IMU made that did not arrive (summary.json samples.lost). status: the status value the firmware sent with the sample. |  | [session.py:186](../host/session.py#L186)<br>[session.py:193](../host/session.py#L193) | code+data |
| `v0`<br>`v1`<br>`v2`<br>`v3` | float (5 decimals) | as the sensor | The sample: quaternion w, x, y, z, or x, y, z of the accelerometer / gyroscope / magnetometer (v3 empty). |  | [session.py:186](../host/session.py#L186)<br>[session.py:187](../host/session.py#L187) | code+data |

#### `imu_daq.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `frame`<br>`t_us` | int | count; us | One row per IMU packet read on the DAQ digital line P0.0 (SID Lab brace firmware): frame number and 32-bit board time inside the packet. | one row per packet | [sidlab_link.py:176](../host/sidlab_link.py#L176)<br>[server.py:834](../host/server.py#L834) | code+data |
| `daq_t_s`<br>`frame_t_s`<br>`late_ms` | float | s; s; ms | daq_t_s: DAQ time of the packet's first start bit. frame_t_s: the frame time on the DAQ clock, from a line fitted between t_us and the packet times (earliest 20 %). late_ms: how much later than that the packet went out. | DAQ clock | [sidlab_link.py:176](../host/sidlab_link.py#L176)<br>[sidlab_link.py:155](../host/sidlab_link.py#L155) | code+data |
| `<IMU>_ok`<br>`<IMU>_fresh`<br>`<IMU>_w`<br>`<IMU>_x`<br>`<IMU>_y`<br>`<IMU>_z`<br>`<IMU>_age_us` | as imu.csv |  | As in imu.csv, decoded from the packet. |  | [sidlab_link.py:176](../host/sidlab_link.py#L176)<br>[sidlab_link.py:179](../host/sidlab_link.py#L179) | code+data |

#### `daq_raw.f32`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `(whole file)` | binary, float32 | V | NI-DAQ samples without a header: n_samples x n_channels, one sample of every channel after the other, channels in the order of daq_meta.json 'channels' (SYNC first, then the EMG inputs). Read: numpy.fromfile(path, 'float32').reshape(-1, n_channels). | daq_meta.json rate_hz | [daq.py:149](../host/daq.py#L149)<br>[daq.py:243](../host/daq.py#L243) | code+data |

#### `daq_meta.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `device`<br>`channels`<br>`rate_hz`<br>`range_v`<br>`terminal`<br>`n_samples`<br>`dtype`<br>`layout`<br>`file`<br>`error` | text / list / number | Hz; V | How daq_raw.f32 was recorded: NI device, channel list in file order, sample rate, input range (+-V), terminal configuration (RSE or DIFF), samples written, storage format, file name, error text. |  | [daq.py:241](../host/daq.py#L241) | code+data |
| `pc_start_s` | float | s | PC time at which the DAQ task was started (same PC clock as the events). | PC clock | [daq.py:243](../host/daq.py#L243) | code+data |
| `channel_labels` | list of objects |  | Per channel: chan, name, muscle, side, group, from the channel map in channels.py at the time of the recording (the map changed between sessions, so read it from this file, not from the current code). |  | [daq.py:245](../host/daq.py#L245)<br>[channels.py:16](../host/channels.py#L16) | code+data |
| `data_line` | object |  | Only when the IMU data line was recorded: line, rate_hz of the digital sampling, baud, packets, bad_checksums, error, file (imu_daq.csv). |  | [daq.py:247](../host/daq.py#L247) | code+data |

#### `daq_pulses.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `pulse`<br>`rise_s`<br>`width_ms` | int; float; float | count; s; ms | Every SYNC pulse the DAQ saw: running number, time of the rising edge from the first DAQ sample, width. imu_daq firmware: 3 ms = frame 0, 1 ms = every other frame. SID Lab firmware: the width codes the frame number. | one row per pulse | [session.py:388](../host/session.py#L388)<br>[imu_daq.ino:22](../firmware/imu_daq/imu_daq.ino#L22)<br>[imu_daq.md:200](../docs/imu_daq.md#L200) | code+data |

#### `emg.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `sample`<br>`daq_time_s` | int; float (6 decimals) | count; s | DAQ sample number and its time, sample / rate_hz: the same clock as imu_synced.csv daq_time_s. | daq_meta.json rate_hz | [emg_export.py:56](../host/emg_export.py#L56) | code+data |
| `imu_frame` | int | count | The IMU frame whose SYNC pulse came last at or before this sample; -1 before frame 0. Join with imu_synced.csv frame. The column is missing when the frames have no DAQ time. |  | [emg_export.py:61](../host/emg_export.py#L61) | code+data |
| `SYNC_V`<br>`<SENSOR>_V` | float (6 decimals) | V | Every DAQ channel in volts at the DAQ input, no filtering: the SYNC line and the EMG inputs (MyoWare 2 sensors), named after daq_meta.json channel_labels name (EMG1.. or EMG01..). Muscle and side of each channel: channel_labels. Which MyoWare 2 output (raw, rectified or envelope) was wired is not written in any file of the recording. | daq_meta.json rate_hz | [emg_export.py:48](../host/emg_export.py#L48)<br>[emg_export.py:63](../host/emg_export.py#L63)<br>[README.md:14](../README.md#L14) | code+data |

#### `clock_sync.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `token`<br>`pc_send_unix_s`<br>`pc_recv_unix_s`<br>`rtt_ms`<br>`board_t_us` | int; float; float; float; int | -; s; s; ms; us | One row per ping: its number, PC time sent and answered, round-trip time, and the board clock in the answer. The board time is taken as the middle of the round trip; the fastest third of the pings gives the fit used for pc_unix_s. | PC clock and board clock | [session.py:123](../host/session.py#L123)<br>[clocksync.py:5](../host/clocksync.py#L5) | code+data |

#### `events.csv`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `pc_unix_s`<br>`pc_time` | float (6 decimals); text | s, Unix epoch; local time | PC time of the event, as a number and as local date and time with milliseconds. | PC clock | [session.py:120](../host/session.py#L120)<br>[session.py:201](../host/session.py#L201) | code+data |
| `board_t_us`<br>`frame`<br>`type`<br>`detail` | int or empty; int or empty; text; text | us; count | Board time and frame of the event where the board reported them, the event type (rows below) and its text. |  | [session.py:120](../host/session.py#L120) | code+data |
| `type = start`<br>`stop` |  |  | The board's answer to start / stop (frame 0 at start; the frame count at stop), or the first frame seen and the stop of the frame clock with the SID Lab firmware. |  | [server.py:281](../host/server.py#L281)<br>[server.py:286](../host/server.py#L286) | code+data |
| `type = marker`<br>`spine_cal` |  |  | marker: the operator's marker with its text. spine_cal: the Spine view calibration was changed during the recording (detail = the sensor map). |  | [server.py:526](../host/server.py#L526)<br>[server.py:1009](../host/server.py#L1009) | code+data |
| `type = board_<EVENT>`<br>`board_error` |  |  | An event line of the board about one IMU (the type is whatever the board names; the code handles stall, restarted and found, the recordings on the lab PC hold only board_restart_failed) or an error line of the board. |  | [server.py:299](../host/server.py#L299)<br>[server.py:303](../host/server.py#L303) | code+data |
| `type = daq_error`<br>`daq_missing`<br>`abort` |  |  | DAQ problems during the recording and a recording that was aborted (detail = the reason). |  | [server.py:599](../host/server.py#L599)<br>[server.py:613](../host/server.py#L613)<br>[server.py:764](../host/server.py#L764) | code+data |
| `type = gopro_start`<br>`gopro_stop` |  |  | The GoPro cameras that started / stopped (detail = their names). Request times are in video/video.json. |  | [server.py:581](../host/server.py#L581)<br>[server.py:760](../host/server.py#L760) | code+data |

#### `session.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `subject`<br>`date`<br>`task`<br>`task_name`<br>`trial`<br>`notes`<br>`height_cm`<br>`subject_id`<br>`label` | text / int / number | height_cm: cm | What the operator entered: subject, date id (yymmdd), task key and name (host/static/tasks.json), trial number, notes, body height; subject_id (subNN) and label (folder name without the subject) are added by the recorder. |  | [app.js:1827](../host/static/app.js#L1827)<br>[session.py:95](../host/session.py#L95) | code+data |
| `app_version`<br>`port`<br>`board_link`<br>`pc_start_unix_s` | text; text; text; float | pc_start_unix_s: s, Unix epoch | Host program version, serial port, how the board was read (usb, or daq = through the DAQ data line only), PC time when Start was pressed. |  | [server.py:550](../host/server.py#L550)<br>[server.py:551](../host/server.py#L551) | code+data |
| `firmware` | object |  | The board's own description at connection (@HELLO line): fw (imu_daq, teensy_spine_imu, ...), ver, board, frame_us (frame period), report_ms, sensor_ms, mag_ms, quat, sensors, pods (IMU names in column order), sync pulse widths and more, depending on the firmware. |  | [server.py:550](../host/server.py#L550)<br>[imu_daq.ino:50](../firmware/imu_daq/imu_daq.ino#L50) | code+data |
| `orientation_mode`<br>`orientation_mode_name` | text |  | Which quaternion the IMUs sent: game (game rotation vector) or rv (rotation vector with magnetometer), and the same in words. |  | [server.py:553](../host/server.py#L553)<br>[server.py:45](../host/server.py#L45) | code+data |
| `daq_config` | object |  | DAQ settings at Start: enabled, device, sync_chan, extra_chans (EMG inputs), rate, range, terminal, require, data_line. |  | [server.py:552](../host/server.py#L552) | code+data |
| `calibration_session`<br>`calibration_when`<br>`kind`<br>`calibration_seconds` | text / number | s | calibration_session / _when: the static calibration this trial relies on (copied as calibration.json). kind = static_calibration and calibration_seconds: only in a static calibration recording. |  | [server.py:569](../host/server.py#L569)<br>[server.py:657](../host/server.py#L657) | code+data |
| `gopro`<br>`emgcal` | object |  | gopro: per camera serial, model, ok, settings (when cameras were used). emgcal: kind, target, seconds of an EMG normalization recording (task emg_...), sent by the EMG page. |  | [server.py:582](../host/server.py#L582)<br>[emg.js:544](../host/static/emg.js#L544) | code+data |

#### `summary.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `session`<br>`started`<br>`frames_received`<br>`first_frame`<br>`last_frame`<br>`missing_frames`<br>`markers`<br>`frame_us`<br>`frames_sent_by_board`<br>`board_stop` | text / int / object | frame_us: us | Quality report written at Stop: folder name, local start time, frames written, first and last frame number, missing frames (jumps in the frame number), markers, frame period, the frame count the board reported, and the board's whole stop message. |  | [session.py:286](../host/session.py#L286)<br>[session.py:292](../host/session.py#L292) | code+data |
| `duration_s`<br>`rate_hz`<br>`frame_interval_ms` | float; float; object | s; Hz; ms | From t_us of imu.csv: last minus first, (frames - 1) / duration, and mean / sd / min / max of the frame interval with the number of intervals over twice the period. | board clock | [session.py:326](../host/session.py#L326)<br>[session.py:330](../host/session.py#L330) | code+data |
| `pods`<br>`sensor_rates` | object per IMU | %; frames; Hz | pods: found, fresh_pct (share of frames with a new quaternion), longest_gap_frames. sensor_rates (firmware with sensors): quat_hz, acc_hz, gyr_hz, mag_hz = new samples per second, their *_new_pct, mag_accuracy_last. |  | [session.py:341](../host/session.py#L341)<br>[session.py:356](../host/session.py#L356) | code+data |
| `clock_sync` | object | ms; ppm | The board-to-PC clock fit of this recording: n pings, rtt_ms_median, rtt_ms_min, drift_ppm, resid_ms, uncertainty_ms (half the median round trip of the pings used); or error when there were no pings. |  | [session.py:363](../host/session.py#L363)<br>[clocksync.py:57](../host/clocksync.py#L57) | code+data |
| `daq_sync` | object | ms | How the SYNC pulses were matched to the frames: pulses_total, frames, frames_without_pulse, extra_pulses, interval_ms, ok (true = every frame has its pulse), reason when not, method (frame-coded SYNC or data-line packets), board_vs_daq (drift_ppm and residual of board time against DAQ time). |  | [session.py:369](../host/session.py#L369)<br>[daq.py:327](../host/daq.py#L327)<br>[sidlab_link.py:248](../host/sidlab_link.py#L248)<br>[daq.py:367](../host/daq.py#L367) | code+data |
| `daq`<br>`emg_csv`<br>`emg_csv_error` | object; text |  | daq: copy of daq_meta.json. emg_csv: name of the EMG table written (emg.csv), or the error that prevented it. |  | [session.py:383](../host/session.py#L383)<br>[session.py:395](../host/session.py#L395) | code+data |
| `i2c_buses`<br>`samples`<br>`samples_dropped_by_board` | object; object; int | ms; Hz | Teensy firmware: per I2C bus avg_ms, max_ms and over8 (frames over 8 ms) while recording. samples (firmware with S lines): per IMU and sensor n, lost, received_pct, hz. samples_dropped_by_board: the board's own count. |  | [session.py:303](../host/session.py#L303)<br>[session.py:312](../host/session.py#L312)<br>[session.py:314](../host/session.py#L314) | code+data |
| `dir`<br>`sd_card`<br>`daq_data_line`<br>`aborted` | text; object; object; text |  | dir: folder path on the recording PC. sd_card: the Teensy SD copy (file, lines, frames, used). daq_data_line: packets, bad_checksums, missing_frames, late_packets of imu_daq.csv. aborted: the reason, when the recording did not end with Stop. |  | [server.py:785](../host/server.py#L785)<br>[server.py:787](../host/server.py#L787)<br>[server.py:789](../host/server.py#L789)<br>[server.py:792](../host/server.py#L792) | code |

#### `spine_cal.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `q0`<br>`B`<br>`map`<br>`when`<br>`height_cm` | object / list / text / number | height_cm: cm | The Spine view calibration at the time of the recording: q0 = each IMU's quaternion in the neutral posture, B = body axes from the forward bend (X left, Z up, Y posterior), map = which IMU is which spine level, when, body height. |  | [server.py:1075](../host/server.py#L1075)<br>[app.js:1463](../host/static/app.js#L1463) | code+data |

#### `calibration.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `kind`<br>`session`<br>`subject`<br>`when`<br>`seconds`<br>`frames`<br>`limits`<br>`imus`<br>`emg`<br>`problems`<br>`ok` | text / number / object |  | Result of the static calibration (standing still): per IMU the mean quaternion, movement during the hold, tilt, gyroscope bias and noise, accelerometer noise, magnetic field; per EMG channel rest RMS (rms_mv), baseline drift and offset in mV, and whether the input copies SYNC (floating). limits: 3 deg movement, 3 deg/s gyroscope noise (lab thresholds). Copied into every later trial. |  | [calibration.py:44](../host/calibration.py#L44)<br>[calibration.py:21](../host/calibration.py#L21)<br>[server.py:568](../host/server.py#L568) | code+data |

#### `setup_check.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `imu`<br>`emg`<br>`imu_segments`<br>`saved`<br>`date`<br>`subject` | object / text |  | The operator's attachment and data-quality checklists for the IMUs and the EMG, the IMU-to-segment assignment, and when it was saved. Copied into every later trial. |  | [workflow.js:429](../host/static/workflow.js#L429)<br>[expinfo.py:52](../host/expinfo.py#L52) | code+data |

#### `session_info.json, participant.json, jig_alignment.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `(whole file)` | JSON |  | Experiment information saved per date and subject and copied into every later trial: who ran the session, the participant's details (personal data: never copy into documents or git), the IMU quaternions in the jig. None of the wired recordings on the lab PC (2026-12-08) holds these files. |  | [expinfo.py:18](../host/expinfo.py#L18)<br>[server.py:565](../host/server.py#L565) | code |

#### `emg_norm.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `(whole file)` | JSON |  | EMG normalization of the subject (rest, MVC / RVC values from the EMG page), copied into every later trial; processing.band_hz names the band-pass used. None of the wired recordings on the lab PC (2026-12-08) holds this file. |  | [emgnorm.py:167](../host/emgnorm.py#L167)<br>[server.py:562](../host/server.py#L562) | code |

#### `video/video.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `note`<br>`start`<br>`stop`<br>`files` | text; object; object; object | s, Unix epoch | GoPro recording: per camera the PC times of the start and stop requests and the downloaded files. The times are PC clock; the frame-accurate offset needs the sync LED. | PC clock | [gopro.py:600](../host/gopro.py#L600)<br>[gopro.py:609](../host/gopro.py#L609) | code+data |

#### `video/<trial>_<CAM>.mp4`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `(whole file)` | MP4 |  | The video of one camera, downloaded after Stop. |  | [gopro.py:600](../host/gopro.py#L600) | code+data |

#### `data/calibration_last.json, data/spine_cal_last.json, data/expinfo_last.json`

| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |
|---|---|---|---|---|---|---|
| `(whole file)` | JSON |  | State of the GUI in the data root, not part of a recording: the last static calibration, Spine view calibration and session information. |  | [server.py:681](../host/server.py#L681)<br>[server.py:1005](../host/server.py#L1005)<br>[expinfo.py:19](../host/expinfo.py#L19) | code+data |

<!-- END GENERATED TABLES -->

## 7. Not established

These points are not answered by the code or by the recordings that were checked.

- **Sensor axes on the body.** The files give vectors in each BNO085's own axes. How those axes sit on the housing
  and on the back is not recorded anywhere in the data.
- **Sample time inside the IMU.** `t_us − <IMU>_age_us` is when the Teensy read the report, not when the BNO085
  took the sample. The delay inside the chip and its filters is not in the files.
- **EMG signal chain.** Band-pass, gain and resampling are done by the Trigno sensor and the Trigno Control Utility;
  the code only stores the numbers it receives. The unit (V) is what the SDK reports per channel.
- **AUX channel content** for modes other than 40 (which channel is which axis, and its unit) was not seen in data.
- **Horizontal axes of the game rotation vector's world frame** are arbitrary per IMU by design. For the rotation
  vector, the +Y = magnetic north reading above is one trial in one room.
- **Rows marked `code`** in section 6 were not seen in the checked recordings: `imu_corrected.*`,
  `jig_calibration.*`, the three sync offset files, `summary.json` `sensor_correction`, and the `events.csv` kinds
  `link`, `emg_start_error`, `emg_stop_error`, `emg_stop_trigger`.
- **Accelerometer rate** above the requested 50 Hz (section 5).
- **Oblique EMG channels at exactly 0** in six MVC repetitions (section 5): whether the sensors were off, unpaired
  or not sending is not in the files that were read.
- **Electrode positions** of the wireless EMG: the files hold the sensor names only (`LES_R` …). The wired
  `daq_meta.json` holds a muscle and side per channel as typed into the channel map.
- **Wired system:** which MyoWare 2 output (raw, rectified or envelope) was wired to the DAQ is not in any file;
  the direction of the quaternion and the sensor units were not tested on wired data; `session_info.json`,
  `participant.json`, `jig_alignment.json`, `emg_norm.json`, and the `summary.json` keys `dir`, `sd_card`,
  `daq_data_line`, `aborted` were not seen in the 18 recordings.

## 8. Keeping this file true

The csv is the source. After a change to a file a recording holds:

```
cd imu_wireless
python tools/data_dictionary.py --update          finds the cited lines again, rewrites the tables above
python tools/data_dictionary.py --check           fails when a cited line is gone or the tables are out of date
python tools/data_dictionary.py --data data       compares with the recordings on this PC
python tools/data_dictionary.py --data ../data --system wired
python tools/data_dictionary.py --xlsx            writes data_dictionary.xlsx again (needs openpyxl)
python -m unittest host.tests.test_data_dictionary
```

The test also records a short simulated trial with each system and fails when a file gets a column or key that
this dictionary does not name.
