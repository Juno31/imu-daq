"""One recording on the PC: data/<date>/<subject>/<subject>_<task>_trialNN/

  imu.csv         every frame that arrived over the link: frame, t_us (board clock), pc_time_s, per IMU ok, fresh,
                  w, x, y, z, then per IMU age_us (same columns as the SD file, plus pc_time_s); with extras on
                  (every recording by default, and jig recordings) then per IMU ax, ay, az [m/s^2], gx, gy, gz [rad/s],
                  acc_new, gyr_new. Accelerometer / gyroscope come at 50 Hz (firmware EXTRAS_US) in 100 Hz frames: each
                  frame holds the newest sample, acc_new / gyr_new = 1 on the frame where a new one arrived.
                  Only the IMUs in use: an IMU excluded in the Connection check has no columns (session.json
                  "excluded_imus" lists them; the Teensy's SD copy still holds every IMU)
  mag.csv         only with the magnetometer comparison on (Settings, IMU recording; firmware 2.5): one row per frame in
                  which an IMU got a new rotation vector (BNO085 fusion WITH the magnetometer) or magnetic field sample:
                  frame (joins imu.csv), pc_time_s, then per IMU mw, mx, my, mz (rotation vector), rv_err [rad] (the
                  BNO085's accuracy estimate), bx, by, bz [uT] (calibrated field, sensor axes), rv_acc, mag_acc
                  (0 unreliable .. 3 high), rv_new, mag_new (1 = new in this frame, else the value is the last one).
                  imu.csv is unchanged: its quaternion stays the game rotation vector. mag_compare.json = the
                  comparison of the two (host/mag_compare.py), written when the recording stops
  events.csv      start / stop / markers / link drops with PC time, frame and board time
                  beep_start / beep_stop = when the GUI's start / stop tone began on the PC's speakers (Settings,
                  IMU recording, Beep ...; server.py _beep). beep_stop comes about 0.1 s after the IMUs stopped
  session.json    what, who, when, board / bridge information, IMU names; "imu_recording": false = recorded with
                  Record IMU off (Settings): the folder then has no imu.csv, only events.csv, EMG and / or video
  summary.json    frames, missing frames (with ranges), duration, SD file name, gap filling result, and per IMU the
                  rate of new quaternions / accelerometer / gyroscope samples that arrived (rates_hz)
  sd_TRIALnnn.CSV the Teensy's SD copy, when fetched; imu_filled.csv = imu.csv with its gaps filled from it
  session_record.json (session + participant; older folders: session_info.json, participant.json),
  jig_alignment.json, spine_cal.json                                         copied in at the start
  spine_kinematics.csv / .json  written when the recording stops (host/spine_export.py): per frame the sensor-to-sensor
                  orientations of adjacent IMUs, the joint rotations / angles and kyphosis / lordosis of the Review
                  page; the .json names every column (unit, sign, frame). Rewritten when the gaps are filled
  video/          with GoPros on (host/gopro.py): video.json (cameras, shutter times on the PC clock, files copied or
                  still on the SD card), <name>_camN[_chNN].mp4, sync_tap.json / sync.json (video <-> IMU offset);
                  the shutter steps are also gopro_* rows in events.csv with the board time t_us
"""
import csv
import glob
import json
import os
import re
import shutil
import time


def date_id(s):
    """'2026-11-28' / '261128' / '' (today) -> '261128'"""
    d = re.sub(r"\D", "", s or "")
    if len(d) == 8:
        d = d[2:]
    return d if len(d) == 6 else time.strftime("%y%m%d")


def clean_id(s, default):
    s = re.sub(r"[^A-Za-z0-9_-]+", "", (s or "").strip())
    return s or default


RECORD = "session_record"       # data/<date>/<subject>/session_record.json: {"session": {...}, "participant": {...}}


def read_record(folder):
    """Session + participant information of a subject folder (or of a trial folder, which has a copy):
    {"session": dict | None, "participant": dict | None, "saved", "source"}. Reads session_record.json; a folder from
    before 2026-12-04 has session_info.json and participant.json instead, read the same way (source "legacy")."""
    rec = read_json(os.path.join(folder, RECORD + ".json"))
    if isinstance(rec, dict) and ("session" in rec or "participant" in rec):
        return {"session": rec.get("session"), "participant": rec.get("participant"), "saved": rec.get("saved"), "source": RECORD + ".json"}
    si, pa = read_json(os.path.join(folder, "session_info.json")), read_json(os.path.join(folder, "participant.json"))
    if si or pa:
        return {"session": si, "participant": pa, "saved": (pa or si).get("saved"), "source": "legacy"}
    return {"session": None, "participant": None, "saved": None, "source": None}


def write_record(folder, session=None, participant=None):
    """Save one or both parts into session_record.json; a part not given keeps what was there (also from the old files)."""
    old = read_record(folder)
    now = time.strftime("%Y-%m-%d %H:%M:%S")
    parts = {}
    for k, new in (("session", session), ("participant", participant)):
        parts[k] = dict(new, saved=now) if new is not None else old[k]
    rec = {"format": 1, "saved": now, "date": os.path.basename(os.path.dirname(folder)), "subject": os.path.basename(folder),
           "session": parts["session"], "participant": parts["participant"]}
    os.makedirs(folder, exist_ok=True)
    write_json(os.path.join(folder, RECORD + ".json"), rec)
    return rec


def subject_dir(root, date, subject):
    return os.path.join(root, date_id(date), clean_id(subject, "sub01"))


def next_trial(root, date, subject, task):
    d = subject_dir(root, date, subject)
    pre = f"{clean_id(subject, 'sub01')}_{clean_id(task, 'task')}_trial"
    nums = [int(m.group(1)) for p in glob.glob(os.path.join(d, pre + "*"))
            if (m := re.search(r"_trial(\d+)$", p))]
    return max(nums, default=0) + 1


def write_json(path, data):
    tmp = path + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(data, f, indent=2, ensure_ascii=False)
    os.replace(tmp, path)


def read_json(path):
    try:
        with open(path, encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return None


# ---------------- orientation relative to the jig alignment ----------------
# <IMU>_jw/_jx/_jy/_jz = conj(q_jig) * q, with q_jig that IMU's mean quaternion while all IMUs sat in the jig with the
# same orientation (jig_alignment.json, step 3a). Every IMU then reads identity in the jig pose, so all of them share
# one frame: the jig's. Valid while no IMU restarted after the alignment (game rotation vector: a restart sets a
# new heading); session.json "jig_zero" says whether that held when the recording started.
def _qmul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def jig_refs(alignment, names):
    """{imu: conj(q_mean)} from a jig_alignment.json dict, for the IMUs it has."""
    out = {}
    for n in names:
        q = ((alignment or {}).get("imus") or {}).get(n, {}).get("q_mean")
        if q and len(q) == 4:
            s = sum(v * v for v in q) ** 0.5 or 1.0
            out[n] = (q[0] / s, -q[1] / s, -q[2] / s, -q[3] / s)
    return out


def jig_zeroed(ref, q):
    """conj(q_jig) * q as 4 strings (w >= 0), or 4 empty strings."""
    if ref is None or q is None:
        return ["", "", "", ""]
    try:
        z = _qmul(ref, [float(v) for v in q])
    except (TypeError, ValueError):
        return ["", "", "", ""]
    s = (-1.0 if z[0] < 0 else 1.0) / ((sum(v * v for v in z) ** 0.5) or 1.0)
    return [f"{v * s:.5f}" for v in z]


MAG_COLS = ("mw", "mx", "my", "mz", "rv_err", "bx", "by", "bz", "rv_acc", "mag_acc", "rv_new", "mag_new")


class Recording:
    def __init__(self, root, meta, names, extras=False, imu=True, mag=False):
        self.root = root
        self.imu = bool(imu)                         # False (Record IMU off): no imu.csv, the trial is EMG / video only
        sub = subject_dir(root, meta.get("date"), meta.get("subject"))
        os.makedirs(sub, exist_ok=True)
        subj, task = clean_id(meta.get("subject"), "sub01"), clean_id(meta.get("task"), "task")
        trial = int(meta.get("trial") or next_trial(root, meta.get("date"), subj, task))
        while True:                                  # never overwrite a recording
            name = f"{subj}_{task}_trial{trial:02d}"
            self.dir = os.path.join(sub, name)
            if not os.path.exists(self.dir):
                break
            trial += 1
        os.makedirs(self.dir)
        self.name, self.names, self.extras = name, list(names), bool(extras)
        self.rel = os.path.relpath(self.dir, root).replace(os.sep, "/")
        self.meta = dict(meta, date=date_id(meta.get("date")), subject=subj, task=task, trial=trial, name=name,
                         imus=self.names, created=time.strftime("%Y-%m-%d %H:%M:%S"))
        # session + participant: one record (session_record.json, 2026-12-04); a subject folder from before that has
        # session_info.json / participant.json instead, copied as they are
        has_record = os.path.isfile(os.path.join(sub, RECORD + ".json"))
        for k in ((RECORD,) if has_record else ("session_info", "participant")) + ("jig_alignment",):
            src = os.path.join(sub, k + ".json")
            if os.path.isfile(src):
                shutil.copy2(src, os.path.join(self.dir, k + ".json"))
        self.jig = read_json(os.path.join(self.dir, "jig_alignment.json"))
        self.jig_ref = jig_refs(self.jig, self.names)
        self.meta["jig_zero"] = ({"columns": "<IMU>_jw,_jx,_jy,_jz = conj(q_jig) * q", "alignment_when": self.jig.get("when"),
                                  "imus": sorted(self.jig_ref)} if self.jig_ref else None)
        write_json(os.path.join(self.dir, "session.json"), self.meta)
        self.f = open(os.path.join(self.dir, "imu.csv"), "w", newline="", buffering=1 << 16) if self.imu else None
        self.w = csv.writer(self.f) if self.imu else None
        head = ["frame", "t_us", "pc_time_s"]
        for n in self.names:
            head += [f"{n}_ok", f"{n}_fresh", f"{n}_w", f"{n}_x", f"{n}_y", f"{n}_z"]
        head += [f"{n}_age_us" for n in self.names]
        if self.extras:
            for n in self.names:
                head += [f"{n}_ax", f"{n}_ay", f"{n}_az", f"{n}_gx", f"{n}_gy", f"{n}_gz", f"{n}_acc_new", f"{n}_gyr_new"]
        if self.jig_ref:                             # orientation relative to the jig alignment (always last)
            for n in self.names:
                head += [f"{n}_jw", f"{n}_jx", f"{n}_jy", f"{n}_jz"]
        if self.imu:
            self.w.writerow(head)
        # magnetometer comparison: rotation vector + field in a file of their own, joined to imu.csv by frame number
        # (over the dongle an 'M' packet can arrive after its frame, so it cannot be a column of that frame's row)
        self.mag = bool(mag) and self.imu
        self.mf = open(os.path.join(self.dir, "mag.csv"), "w", newline="", buffering=1 << 16) if self.mag else None
        self.mw = csv.writer(self.mf) if self.mag else None
        self.mag_rows = 0
        self.mag_counts = {n: 0 for n in self.names}
        if self.mag:
            self.mw.writerow(["frame", "pc_time_s"] + [f"{n}_{c}" for n in self.names for c in MAG_COLS])
        self.ef = open(os.path.join(self.dir, "events.csv"), "w", newline="", encoding="utf-8")
        self.ew = csv.writer(self.ef)
        self.ew.writerow(["pc_time_s", "frame", "t_us", "kind", "text"])
        self.frames = self.missing = self.markers = 0
        self.counts = {n: [0, 0, 0] for n in self.names}   # new quaternions, accelerometer, gyroscope samples per IMU
        self.gaps = []                               # [first missing frame, count]
        self.last_frame = self.last_t = None
        self.first_t = None
        self.t0 = time.time()
        self.started = False
        self.closed = False
        self.sd_file = None
        self.flush_t = time.time()

    def begin(self, sd_file):
        self.started = True
        self.sd_file = sd_file if sd_file and sd_file != "-" else None
        self.t0 = time.time()
        self.event("start", f"SD file {self.sd_file or 'none'}" if self.imu else "IMU recording off: EMG / video only")

    def frame(self, f, t_us, pc, x=None):
        if not self.imu:
            return
        num = f["frame"]
        if self.last_frame is not None and num > self.last_frame + 1:
            gap = num - self.last_frame - 1
            self.missing += gap
            self.gaps.append([self.last_frame + 1, gap])
        elif self.last_frame is not None and num <= self.last_frame:
            return                                   # repeated / old frame
        elif self.last_frame is None and num > 0:    # the recording's first frames did not arrive
            self.missing += num
            self.gaps.append([0, num])
        if self.first_t is None:
            self.first_t = t_us
        self.last_frame, self.last_t = num, t_us
        row = [num, t_us, f"{pc:.4f}"]
        for k in range(len(self.names)):
            q = f["q"][k]
            row += [f["ok"][k], f["fresh"][k], f"{q[0]:.5f}", f"{q[1]:.5f}", f"{q[2]:.5f}", f"{q[3]:.5f}"]
        row += f["age_us"][:len(self.names)]
        for k, n in enumerate(self.names):
            self.counts[n][0] += 1 if f["fresh"][k] and f["ok"][k] else 0
        if self.extras:
            for k in range(len(self.names)):
                if x and k < len(x["acc"]):
                    a, g = x["acc"][k], x["gyr"][k]
                    self.counts[self.names[k]][1] += x["acc_new"][k]
                    self.counts[self.names[k]][2] += x["gyr_new"][k]
                    row += [f"{a[0]:.4f}", f"{a[1]:.4f}", f"{a[2]:.4f}", f"{g[0]:.5f}", f"{g[1]:.5f}", f"{g[2]:.5f}",
                            x["acc_new"][k], x["gyr_new"][k]]
                else:
                    row += ["", "", "", "", "", "", 0, 0]
        if self.jig_ref:
            for k, n in enumerate(self.names):
                row += jig_zeroed(self.jig_ref.get(n), f["q"][k] if f["ok"][k] else None)
        self.w.writerow(row)
        self.frames += 1
        if pc - self.flush_t > 1.0:
            self.f.flush()
            self.flush_t = pc

    def mag_row(self, m, pc):
        """One 'M' packet (already cut down to the IMUs in use) -> one mag.csv row."""
        if not self.mag or self.closed:
            return
        row = [m["frame"], f"{pc:.4f}"]
        for k, n in enumerate(self.names):
            if k >= len(m["qm"]):
                row += [""] * 8 + [0, 0, 0, 0]
                continue
            q, b = m["qm"][k], m["mag"][k]
            row += [f"{q[0]:.5f}", f"{q[1]:.5f}", f"{q[2]:.5f}", f"{q[3]:.5f}", f"{m['rv_err'][k]:.4f}",
                    f"{b[0]:.2f}", f"{b[1]:.2f}", f"{b[2]:.2f}", m["rv_acc"][k], m["mag_acc"][k], m["rv_new"][k], m["mag_new"][k]]
            self.mag_counts[n] += m["rv_new"][k]
        self.mw.writerow(row)
        self.mag_rows += 1

    def event(self, kind, text="", pc=None, frame=None, t_us=None, after_close=False):
        """One events.csv row. pc / frame / t_us default to now and the last recorded frame; the GoPro events pass the
        PC time of the request and the newest frame that had arrived by then (also before the IMU recording began)."""
        if self.closed and not after_close:
            return
        frame = self.last_frame if frame is None else frame
        t_us = self.last_t if t_us is None else t_us
        row = [f"{(time.time() if pc is None else pc):.4f}", frame if frame is not None else "",
               t_us if t_us is not None else "", kind, text]
        if self.closed:                                  # the GoPro stops after the IMU recording is closed
            with open(os.path.join(self.dir, "events.csv"), "a", newline="", encoding="utf-8") as f:
                csv.writer(f).writerow(row)
            return
        self.ew.writerow(row)
        self.ef.flush()
        if kind == "marker":
            self.markers += 1

    def summary(self, extra=None):
        dur = (self.last_t - self.first_t) / 1e6 if self.first_t is not None and self.last_t is not None else 0.0
        total = (self.last_frame + 1) if self.last_frame is not None else 0
        nf = self.frames + self.missing                  # frames spanned; each one stands for dur / (nf - 1) s
        span = dur * nf / (nf - 1) if nf > 1 else 0.0
        s = {"name": self.name, "frames": self.frames, "missing": self.missing, "expected": total,
             "missing_pct": round(100.0 * self.missing / total, 3) if total else 0.0,
             "gaps": self.gaps[:200], "duration_s": round(dur, 3),
             "rate_hz": round((self.frames + self.missing - 1) / dur, 2) if dur > 0 else 0.0,
             "markers": self.markers, "sd_file": self.sd_file, "imus": self.names,
             "rates_hz": {n: {k: round(c / span, 1) if span > 0 else 0.0
                              for k, c in zip(("quat", "acc", "gyr") if self.extras else ("quat",), cnt)}
                          for n, cnt in self.counts.items()},
             "stopped": time.strftime("%Y-%m-%d %H:%M:%S")}
        if self.mag:                                     # rotation vectors (with magnetometer) that arrived, per IMU
            s["mag_rows"] = self.mag_rows
            for n, c in self.mag_counts.items():
                s["rates_hz"][n]["rv"] = round(c / span, 1) if span > 0 else 0.0
        if not self.imu:                                 # no frames: the time between start and stop on the PC clock
            s.update(imu_recording=False, duration_s=round(max(0.0, (getattr(self, "t_close", None) or time.time()) - self.t0), 3))
        if extra:
            s.update(extra)
        return s

    def close(self, extra=None):
        if self.closed:
            return read_json(os.path.join(self.dir, "summary.json"))
        self.event("stop", (extra or {}).get("stop_note", ""))
        self.closed = True
        self.t_close = time.time()
        if self.f:
            self.f.close()
        if self.mf:
            self.mf.close()
        self.ef.close()
        s = self.summary(extra)
        write_json(os.path.join(self.dir, "summary.json"), s)
        return s


# ---------------- after the SD copy arrives ----------------
class SdMismatch(ValueError):
    """The SD file with this recording's number holds another recording."""


SD_Q_TOL = 2e-4               # link: int16 / 16384 written with 5 decimals; SD: the same value printed by the Teensy


def check_sd(head, live, shead, sd_rows):
    """Is the SD file the same recording as imu.csv, and does it agree with it? Every frame that is in both must have
    the same Teensy time stamp (t_us; imu.csv counts on past 2^32, the SD file wraps) and the same quaternions.
    match: True (same recording), False (more than 1 % of the common frames have another time stamp: another
    recording's file), None (no frame in common, nothing to compare). q_mismatch: common frames where a quaternion
    component of an IMU that is ok in both differs by more than SD_Q_TOL. sd_gaps: frames missing inside the SD file."""
    lt = head.index("t_us")
    st = shead.index("t_us")
    spos = {h: i for i, h in enumerate(shead)}
    cols = []                                      # (ok, w) column pairs: imu.csv, SD file
    for i, h in enumerate(head):
        if h.endswith("_ok") and h in spos and h[:-3] + "_w" in spos:
            cols.append((i, head.index(h[:-3] + "_w"), spos[h], spos[h[:-3] + "_w"]))
    common = [k for k in live if k in sd_rows]
    t_bad = q_bad = 0
    q_max = 0.0
    for k in common:
        a, b = live[k], sd_rows[k]
        try:
            if (int(a[lt]) - int(b[st])) % (1 << 32):
                t_bad += 1
                continue
            worst = 0.0
            for lo, lw, so, sw in cols:
                if a[lo] == "1" and b[so] == "1":
                    worst = max(worst, max(abs(float(a[lw + j]) - float(b[sw + j])) for j in range(4)))
        except (ValueError, IndexError):
            t_bad += 1
            continue
        q_max = max(q_max, worst)
        q_bad += worst > SD_Q_TOL
    ks = sorted(sd_rows)
    return {"overlap": len(common), "t_mismatch": t_bad, "q_mismatch": q_bad, "q_max_diff": round(q_max, 6),
            "sd_first": ks[0] if ks else None, "sd_last": ks[-1] if ks else None,
            "sd_gaps": (ks[-1] - ks[0] + 1 - len(ks)) if ks else 0,
            "match": None if not common else t_bad <= 0.01 * len(common)}


def fill_from_sd(folder):
    """imu_filled.csv = imu.csv, with every frame missing there taken from the SD copy (pc_time_s empty).
    Returns {from_sd, still_missing}."""
    summ = read_json(os.path.join(folder, "summary.json")) or {}
    sd = os.path.join(folder, f"sd_{summ.get('sd_file')}")
    if not summ.get("sd_file") or not os.path.isfile(sd):
        raise FileNotFoundError("no SD copy in this recording")
    with open(os.path.join(folder, "imu.csv"), newline="") as f:
        rd = csv.reader(f)
        head = next(rd)
        live = {int(r[0]): r for r in rd if r}
    sd_rows = {}
    with open(sd, newline="") as f:
        rd = csv.reader(f)
        shead = next(rd, None)
        if not shead or shead[:3] != ["F", "frame", "t_us"]:
            raise ValueError("the SD file has no frame header")
        width = len(shead)
        for r in rd:
            if len(r) == width and r[0] == "F":
                try:
                    sd_rows[int(r[1])] = r
                except ValueError:
                    pass
    check = check_sd(head, live, shead, sd_rows)
    summ["sd_check"] = check
    if check["match"] is False:                    # another recording's file under the same number (card swapped or
        write_json(os.path.join(folder, "summary.json"), summ)   # cleared since): never fill from it
        raise SdMismatch(f"{summ.get('sd_file')} on the card is not this recording: {check['t_mismatch']} of "
                         f"{check['overlap']} frames that arrived over the link have another time stamp in it")
    last = max(list(live) + list(sd_rows) or [-1])
    from_sd = still = 0
    # frames from the SD copy get the jig-relative columns too (computed here; the SD file has only the raw q)
    jig_cols = [h for h in head if h.endswith(("_jw", "_jx", "_jy", "_jz"))]
    names = [h[:-3] for h in head if h.endswith("_jw")]
    refs = jig_refs(read_json(os.path.join(folder, "jig_alignment.json")), names) if jig_cols else {}
    base = len(head) - len(jig_cols)
    # SD columns by name: the SD file holds every IMU of the board, imu.csv only the IMUs in use (session.json
    # "excluded_imus"); a column the SD file does not have (pc_time_s) stays empty
    spos = {h: i for i, h in enumerate(shead)}
    src_col = [spos.get(h) for h in head[:base]]
    with open(os.path.join(folder, "imu_filled.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(head + ["src"])
        for k in range(last + 1):
            if k in live:
                w.writerow(live[k] + ["link"])
            elif k in sd_rows:
                r = sd_rows[k]
                row = [r[i] if i is not None else "" for i in src_col]
                if jig_cols:
                    for n in names:                              # SD columns: per IMU ok, fresh, w, x, y, z
                        o = spos.get(n + "_ok")
                        ok = o is not None and r[o] == "1"
                        row += jig_zeroed(refs.get(n), r[o + 2:o + 6] if ok else None)
                w.writerow(row + ["sd"])
                from_sd += 1
            else:
                still += 1
    res = {"from_sd": from_sd, "still_missing": still, "sd_frames": len(sd_rows), "check": check}
    summ["filled"] = res
    write_json(os.path.join(folder, "summary.json"), summ)
    return res


def list_recordings(root, limit=300):
    out = []
    for s in glob.glob(os.path.join(root, "*", "*", "*", "summary.json")):
        d = os.path.dirname(s)
        summ = read_json(s) or {}
        meta = read_json(os.path.join(d, "session.json")) or {}
        out.append({"rel": os.path.relpath(d, root).replace(os.sep, "/"), "name": os.path.basename(d),
                    "date": meta.get("date"), "subject": meta.get("subject"), "task": meta.get("task"),
                    "trial": meta.get("trial"), "created": meta.get("created"),
                    "duration_s": summ.get("duration_s"), "frames": summ.get("frames"), "missing": summ.get("missing"),
                    "sd_file": summ.get("sd_file"), "filled": summ.get("filled"),
                    "has_sd": bool(summ.get("sd_file")) and os.path.isfile(os.path.join(d, f"sd_{summ.get('sd_file')}")),
                    "mtime": os.path.getmtime(s)})
    out.sort(key=lambda r: r["mtime"], reverse=True)
    return out[:limit]


def load_recording(folder, max_points=40000):
    """For the Review page: times, quaternions per IMU, events, calibration."""
    path = os.path.join(folder, "imu_filled.csv")
    if not os.path.isfile(path):
        path = os.path.join(folder, "imu.csv")
    with open(path, newline="") as f:
        rd = csv.reader(f)
        head = next(rd)
        rows = [r for r in rd if r]
    col = {h: i for i, h in enumerate(head)}
    names = [h[:-3] for h in head if h.endswith("_ok")]
    step = max(1, len(rows) // max_points)
    rows = rows[::step]
    t0 = float(rows[0][col["t_us"]]) if rows else 0.0
    t, frames, q, ok = [], [], {n: [] for n in names}, {n: [] for n in names}
    src = [r[col["src"]] for r in rows] if "src" in col else None     # imu_filled.csv: "link" / "sd" per frame
    for r in rows:
        t.append(round((float(r[col["t_us"]]) - t0) / 1e6, 4))
        frames.append(int(r[col["frame"]]))
        for n in names:
            ok[n].append(int(r[col[n + "_ok"]]))
            q[n].append([float(r[col[f"{n}_{c}"]]) for c in "wxyz"])
    events = []
    try:
        with open(os.path.join(folder, "events.csv"), newline="", encoding="utf-8") as f:
            for e in csv.DictReader(f):
                te = (float(e["t_us"]) - t0) / 1e6 if e.get("t_us") else None
                events.append({"t": te, "frame": e.get("frame"), "kind": e.get("kind"), "text": e.get("text")})
    except OSError:
        pass
    return {"meta": read_json(os.path.join(folder, "session.json")), "summary": read_json(os.path.join(folder, "summary.json")),
            "names": names, "t": t, "frame": frames, "q": q, "ok": ok, "src": src, "events": events, "step": step,
            "source": os.path.basename(path), "cal": read_json(os.path.join(folder, "spine_cal.json"))}
