"""One recording on the PC: data/<date>/<subject>/<subject>_<task>_trialNN/

  imu.csv         every frame that arrived over the link: frame, t_us (board clock), pc_time_s, per IMU ok, fresh,
                  w, x, y, z, then per IMU age_us (same columns as the SD file, plus pc_time_s)
  events.csv      start / stop / markers / link drops with PC time, frame and board time
  session.json    what, who, when, board / bridge information, IMU names
  summary.json    frames, missing frames (with ranges), duration, SD file name, gap filling result
  sd_TRIALnnn.CSV the Teensy's SD copy, when fetched; imu_filled.csv = imu.csv with its gaps filled from it
  session_info.json, participant.json, spine_cal.json   copied in at the start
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


class Recording:
    def __init__(self, root, meta, names):
        self.root = root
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
        self.name, self.names = name, list(names)
        self.rel = os.path.relpath(self.dir, root).replace(os.sep, "/")
        self.meta = dict(meta, date=date_id(meta.get("date")), subject=subj, task=task, trial=trial, name=name,
                         imus=self.names, created=time.strftime("%Y-%m-%d %H:%M:%S"))
        for k in ("session_info", "participant"):
            src = os.path.join(sub, k + ".json")
            if os.path.isfile(src):
                shutil.copy2(src, os.path.join(self.dir, k + ".json"))
        write_json(os.path.join(self.dir, "session.json"), self.meta)
        self.f = open(os.path.join(self.dir, "imu.csv"), "w", newline="", buffering=1 << 16)
        self.w = csv.writer(self.f)
        head = ["frame", "t_us", "pc_time_s"]
        for n in self.names:
            head += [f"{n}_ok", f"{n}_fresh", f"{n}_w", f"{n}_x", f"{n}_y", f"{n}_z"]
        head += [f"{n}_age_us" for n in self.names]
        self.w.writerow(head)
        self.ef = open(os.path.join(self.dir, "events.csv"), "w", newline="", encoding="utf-8")
        self.ew = csv.writer(self.ef)
        self.ew.writerow(["pc_time_s", "frame", "t_us", "kind", "text"])
        self.frames = self.missing = self.markers = 0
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
        self.event("start", f"SD file {self.sd_file or 'none'}")

    def frame(self, f, t_us, pc):
        num = f["frame"]
        if self.last_frame is not None and num > self.last_frame + 1:
            gap = num - self.last_frame - 1
            self.missing += gap
            self.gaps.append([self.last_frame + 1, gap])
        elif self.last_frame is not None and num <= self.last_frame:
            return                                   # repeated / old frame
        if self.first_t is None:
            self.first_t = t_us
        self.last_frame, self.last_t = num, t_us
        row = [num, t_us, f"{pc:.4f}"]
        for k in range(len(self.names)):
            q = f["q"][k]
            row += [f["ok"][k], f["fresh"][k], f"{q[0]:.5f}", f"{q[1]:.5f}", f"{q[2]:.5f}", f"{q[3]:.5f}"]
        row += f["age_us"][:len(self.names)]
        self.w.writerow(row)
        self.frames += 1
        if pc - self.flush_t > 1.0:
            self.f.flush()
            self.flush_t = pc

    def event(self, kind, text=""):
        if self.closed:
            return
        self.ew.writerow([f"{time.time():.4f}", self.last_frame if self.last_frame is not None else "",
                          self.last_t if self.last_t is not None else "", kind, text])
        self.ef.flush()
        if kind == "marker":
            self.markers += 1

    def summary(self, extra=None):
        dur = (self.last_t - self.first_t) / 1e6 if self.first_t is not None and self.last_t is not None else 0.0
        total = (self.last_frame + 1) if self.last_frame is not None else 0
        s = {"name": self.name, "frames": self.frames, "missing": self.missing, "expected": total,
             "missing_pct": round(100.0 * self.missing / total, 3) if total else 0.0,
             "gaps": self.gaps[:200], "duration_s": round(dur, 3),
             "rate_hz": round((self.frames + self.missing - 1) / dur, 2) if dur > 0 else 0.0,
             "markers": self.markers, "sd_file": self.sd_file, "imus": self.names,
             "stopped": time.strftime("%Y-%m-%d %H:%M:%S")}
        if extra:
            s.update(extra)
        return s

    def close(self, extra=None):
        if self.closed:
            return read_json(os.path.join(self.dir, "summary.json"))
        self.event("stop", (extra or {}).get("stop_note", ""))
        self.closed = True
        self.f.close()
        self.ef.close()
        s = self.summary(extra)
        write_json(os.path.join(self.dir, "summary.json"), s)
        return s


# ---------------- after the SD copy arrives ----------------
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
    last = max(list(live) + list(sd_rows) or [-1])
    from_sd = still = 0
    with open(os.path.join(folder, "imu_filled.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(head + ["src"])
        for k in range(last + 1):
            if k in live:
                w.writerow(live[k] + ["link"])
            elif k in sd_rows:
                r = sd_rows[k]
                w.writerow([r[1], r[2], ""] + r[3:] + ["sd"])
                from_sd += 1
            else:
                still += 1
    res = {"from_sd": from_sd, "still_missing": still, "sd_frames": len(sd_rows)}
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
