"""MVC / RVC (step 5, after the task trials): EMG-only contractions for amplitude normalization, recorded from the Delsys Trigno through the
same Trigno SDK connection as the trials (delsys.Trigno.start / stop). The IMU board is not used.

One trial = one cued repetition of one protocol test:
  ready (pre_s, relaxed) -> go (hold_s, contract) -> relax (post_s) -> stop -> analysis
The cue times are taken on the PC clock (as events.csv / emg.json); EMG sample 0 is placed at emg.json
emg_t0_window[1] (the latest time it can have been taken: arrival time - samples / fs; it tightens to the network /
TCU delay over the stream), so the analysis window is late by that delay at most.

Folder: data/<date>/<subject>/mvc_rvc/
  <subject>_<kind>-<test>_repNN/   <emg files from the Delsys settings pattern>, emg.json, mvc.json (cues, protocol
                                   row, result per sensor, excluded / aborted)
  normalization.json / .csv        the references from all included reps; copied into every task trial of the participant with EMG
                                   (emg_normalization.json)

Analysis per sensor (EMG column of the trial's EMG csv), on the raw signal with its mean removed (no other filter):
  baseline_mV   RMS over the ready phase (from 0.5 s after it starts to 0.25 s before go)
  peak_mV       largest RMS in a moving window of window_s (default 0.5 s) that lies inside the hold
  mean_mV       RMS over the hold without its first and last rvc_trim_s
  onset_s       first time after ready+0.5 s the 50 ms moving RMS passes half of peak, relative to the go cue
                (reaction to the cue: < 0 = started early)
  value_mV      peak_mV for MVC tests, mean_mV for RVC and REST (resting baseline) recordings
References (normalization.json):
  MVC: per sensor the largest value over all included MVC reps of all MVC tests (several tests, take the maximum:
       Vera-Garcia, Moreside & McGill 2010, J Electromyogr Kinesiol 20:10-16, doi 10.1016/j.jelekin.2009.03.010,
       which also used the 0.5 s moving window)
  RVC: per RVC test and sensor the mean value over its included reps
  spread_pct per test and sensor = (max - min) / max of the included reps; flagged above params.spread_pct (a lab
  default, no cited source)
Standard library only.
"""
import csv
import glob
import json
import math
import os
import re
import threading
import time

import recorder

FOLDER = "mvc_rvc"
KINDS = ("MVC", "RVC")
# Calibration (step 3) "EMG offset": a resting baseline of every sensor with the muscles relaxed (built in, not part
# of the editable protocol). Its value is the RMS over the hold; normalization.json keeps rest_mV per sensor (the
# noise floor / resting offset, e.g. for (EMG - rest) / (MVC - rest)). Duration: a lab default, no cited source.
REST_TEST = {"key": "rest", "kind": "REST", "name": "Resting EMG baseline (offset)", "muscles": "all sensors", "reps": 1,
             "hold_s": 10.0, "rest_s": 0.0, "note": "Relaxed and still in the calibration posture; no talking or movement"}
# Editable in the GUI. The five tests are the lab's protocol (user, 2026-12-04; obliques RVC added and the obliques MVC
# split into left and right, 2026-12-07): RVC of the obliques and of erector spinae + multifidus, MVC of the right
# obliques, of the left obliques and of erector spinae + multifidus (this order: user, 2026-12-07). Postures in "note" and reps / hold / rest are
# lab defaults with no cited source.
# The MVC reference of a sensor is the largest value over all MVC tests (Vera-Garcia et al. 2010, JEK 20:10-16).
DEFAULT_PROTOCOL = [
    {"key": "oblrvc", "kind": "RVC", "name": "Obliques", "muscles": "external / internal obliques",
     "reps": 3, "hold_s": 5.0, "rest_s": 60.0, "note": "Submaximal reference hold for the obliques; set the posture used by the lab protocol"},
    {"key": "esmfrvc", "kind": "RVC", "name": "Erector spinae + multifidus", "muscles": "erector spinae, multifidus",
     "reps": 3, "hold_s": 5.0, "rest_s": 60.0, "note": "Submaximal reference hold; set the posture used by the lab protocol"},
    {"key": "oblr", "kind": "MVC", "name": "Obliques, right", "muscles": "right external / internal obliques",
     "reps": 3, "hold_s": 5.0, "rest_s": 60.0, "note": "Maximal resisted trunk effort for the right obliques; set the posture used by the lab protocol"},
    {"key": "obll", "kind": "MVC", "name": "Obliques, left", "muscles": "left external / internal obliques",
     "reps": 3, "hold_s": 5.0, "rest_s": 60.0, "note": "Maximal resisted trunk effort for the left obliques; set the posture used by the lab protocol"},
    {"key": "esmf", "kind": "MVC", "name": "Erector spinae + multifidus", "muscles": "erector spinae, multifidus",
     "reps": 3, "hold_s": 5.0, "rest_s": 60.0, "note": "Maximal resisted trunk extension; set the posture used by the lab protocol"},
]
# settings.json "mvc" "rev": 2 = the protocol has the obliques RVC and the left / right obliques MVC; 3 = the lab's
# test order (user, 2026-12-07): obliques RVC, erector spinae RVC, obliques MVC right, obliques MVC left, erector
# spinae MVC. A protocol saved before a rev is brought up once by upgrade_protocol(); later edits (also removing
# these tests) are kept. The GUI cannot reorder rows, so a saved order other than this one was not chosen by hand.
PROTOCOL_REV = 3


def upgrade_protocol(rows, rev=1):
    """A protocol saved at an older rev.
    Before 2: the one obliques MVC ("obl") becomes left and right (its reps / hold / rest kept), and the obliques RVC
    is added. Reps already recorded as "obl" stay valid: the MVC reference is the largest value over all MVC tests
    found in the participant's folder.
    Before 3: the lab's tests are put in the order of DEFAULT_PROTOCOL; tests added by hand follow in their order."""
    by = {t["key"]: t for t in DEFAULT_PROTOCOL}
    out = list(rows)
    if rev < 2:
        out = []
        for r in rows:
            if str(r.get("key")) == "obl" and str(r.get("kind", "MVC")).upper() == "MVC":
                keep = {k: r[k] for k in ("reps", "hold_s", "rest_s") if k in r}
                out += [dict(by["obll"], **keep), dict(by["oblr"], **keep)]
            else:
                out.append(r)
        if not any(str(r.get("key")) == "oblrvc" for r in out):
            out.append(dict(by["oblrvc"]))
    if rev < 3:
        rank = {k: i for i, k in enumerate(by)}
        out.sort(key=lambda r: rank.get(str(r.get("key")), len(rank)))      # stable: other tests keep their order
    return out


# The first default (before 2026-12-04 16:50 KST): a saved protocol with exactly these keys is replaced by the one above.
OLD_DEFAULT_KEYS = {"ext", "flex", "bendl", "bendr", "sorensen"}
# manual = 1 (default, user 2026-12-04): an MVC / RVC rep is recorded from Start to Stop, both pressed by the operator
# (no ready / relax timing); 0 = the cued rep (ready pre_s -> contract hold_s -> relax post_s). The resting baseline
# of Calibration is always timed.
MAX_MANUAL_S = 300.0                                  # a forgotten recording stops by itself
DEFAULT_PARAMS = {"window_s": 0.5, "pre_s": 3.0, "post_s": 1.0, "rvc_trim_s": 0.5, "spread_pct": 10.0, "manual": 1.0}
PARAM_LIMITS = {"window_s": (0.05, 5.0), "pre_s": (1.0, 30.0), "post_s": (0.2, 10.0), "rvc_trim_s": (0.0, 5.0),
                "spread_pct": (1.0, 100.0), "manual": (0.0, 1.0)}


def _num(v, lo, hi, what):
    try:
        x = float(v)
    except (TypeError, ValueError):
        raise ValueError(f"{what}: a number") from None
    if not (lo <= x <= hi) or math.isnan(x):
        raise ValueError(f"{what}: {lo:g} to {hi:g}")
    return x


def check_protocol(rows):
    """Clean protocol rows from the GUI; ValueError with a readable message."""
    if not isinstance(rows, list) or not rows:
        raise ValueError("protocol: at least one test")
    out, keys = [], {REST_TEST["key"]}               # "rest" is the built-in resting baseline
    for i, r in enumerate(rows, 1):
        name = str(r.get("name", "")).strip()[:80]
        if not name:
            raise ValueError(f"test {i}: a name")
        key = re.sub(r"[^a-z0-9]+", "", str(r.get("key") or name).lower())[:24] or f"t{i}"
        base, n = key, 2
        while key in keys:
            key, n = f"{base}{n}", n + 1
        keys.add(key)
        kind = str(r.get("kind", "MVC")).upper()
        if kind not in KINDS:
            raise ValueError(f"{name}: kind MVC or RVC")
        out.append({"key": key, "kind": kind, "name": name, "muscles": str(r.get("muscles", "")).strip()[:120],
                    "reps": int(_num(r.get("reps", 3), 1, 20, f"{name}: reps")),
                    "hold_s": round(_num(r.get("hold_s", 5), 1, 60, f"{name}: hold (s)"), 2),
                    "rest_s": round(_num(r.get("rest_s", 60), 0, 900, f"{name}: rest (s)"), 1),
                    "note": str(r.get("note", "")).strip()[:300]})
    return out


def check_params(p):
    out = dict(DEFAULT_PARAMS)
    for k, (lo, hi) in PARAM_LIMITS.items():
        if k in (p or {}):
            out[k] = round(_num(p[k], lo, hi, k), 3)
    return out


def trial_prefix(subject, t):
    """<subject>_mvc-<test> / <subject>_rvc-<test> / <subject>_rest"""
    return f"{subject}_rest" if t["kind"] == "REST" else f"{subject}_{t['kind'].lower()}-{t['key']}"


def folder_of(root, date, subject):
    return os.path.join(recorder.subject_dir(root, date, subject), FOLDER)


def _read_json(path):
    return recorder.read_json(path)


# ---------------- analysis ----------------
def _moving_rms_peak(x, i0, i1, n):
    """Largest RMS of n consecutive samples inside x[i0:i1] and the index of that window's centre."""
    if i1 - i0 < n or n < 1:
        n = max(1, i1 - i0)
        if i1 <= i0:
            return None, None
    s = sum(v * v for v in x[i0:i0 + n])
    best, at = s, i0
    for i in range(i0 + n, i1):
        s += x[i] * x[i] - x[i - n] * x[i - n]
        if s > best:
            best, at = s, i - n + 1
    return math.sqrt(max(best, 0.0) / n), at + n // 2


def _rms(x, i0, i1):
    i0, i1 = max(0, i0), min(len(x), i1)
    if i1 <= i0:
        return None
    return math.sqrt(sum(v * v for v in x[i0:i1]) / (i1 - i0))


def _onset(x, i0, i1, n, level):
    """First centre index in x[i0:i1] where the RMS of n samples reaches level."""
    if level is None or i1 - i0 < n:
        return None
    s = sum(v * v for v in x[i0:i0 + n])
    thr = level * level * n
    if s >= thr:
        return i0 + n // 2
    for i in range(i0 + n, i1):
        s += x[i] * x[i] - x[i - n] * x[i - n]
        if s >= thr:
            return i - n + 1 + n // 2
    return None


def analyze(folder, params=None):
    """Result of one trial folder (mvc.json + EMG files); also stored in mvc.json["result"]."""
    p = check_params(params or {})
    meta = _read_json(os.path.join(folder, "mvc.json")) or {}
    ej = _read_json(os.path.join(folder, "emg.json"))
    if not ej:
        raise RuntimeError("no emg.json in the trial")
    fs = float((ej.get("rates") or {}).get("emg_hz") or 0)
    if not fs:
        raise RuntimeError("EMG rate unknown")
    win = (ej.get("sync") or {}).get("emg_t0_window") or [None, None]
    t0 = win[1] if win[1] is not None else win[0]
    cues = meta.get("cues") or {}
    if t0 is None or cues.get("go") is None or cues.get("relax") is None:
        raise RuntimeError("cue times or EMG start time missing")
    path = os.path.join(folder, (ej.get("files") or {}).get("emg") or "emg.csv")
    with open(path, newline="") as f:
        rd = csv.reader(f)
        head = next(rd)
        cols = [(i, h[:-4]) for i, h in enumerate(head) if h.endswith("_emg")]
        data = [[] for _ in cols]
        for row in rd:
            if len(row) < len(head):
                continue
            for j, (i, _) in enumerate(cols):
                data[j].append(float(row[i]))
    idx = lambda t: int(round((t - t0) * fs))   # noqa: E731  PC time -> EMG sample
    i_ready, i_go, i_relax = idx(cues.get("ready", cues["go"])), idx(cues["go"]), idx(cues["relax"])
    nwin = max(1, int(round(p["window_s"] * fs)))
    ntrim = int(round(p["rvc_trim_s"] * fs))
    n50 = max(1, int(round(0.05 * fs)))
    kind = meta.get("kind", "MVC")
    out = {}
    for (_, label), x in zip(cols, data):
        N = len(x)
        if not N:
            continue
        m = sum(x) / N
        x = [v - m for v in x]
        g0, g1 = max(0, min(N, i_go)), max(0, min(N, i_relax))
        cued = cues.get("ready") is not None           # manual rep: no relaxed lead-in, so no baseline and no onset
        base = _rms(x, i_ready + int(0.5 * fs), i_go - int(0.25 * fs)) if cued else None
        peak, at = _moving_rms_peak(x, g0, g1, nwin)
        mean = _rms(x, g0 + ntrim, g1 - ntrim) if g1 - g0 > 2 * ntrim else _rms(x, g0, g1)
        on = _onset(x, max(0, i_ready + int(0.5 * fs)), g1, n50, peak / 2 if peak else None) if cued else None
        val = peak if kind == "MVC" else mean             # RVC / REST: RMS over the (trimmed) hold
        mv = lambda v: None if v is None else round(v * 1000.0, 6)   # noqa: E731  V -> mV
        out[label] = {"baseline_mV": mv(base), "peak_mV": mv(peak), "mean_mV": mv(mean), "value_mV": mv(val),
                      "peak_at_s": round((at - i_go) / fs, 3) if at is not None else None,
                      "onset_s": round((on - i_go) / fs, 3) if on is not None else None,
                      "ratio": round(val / base, 1) if val and base else None}
    covered = {"first_s": round(-i_go / fs, 3), "last_s": round((len(data[0]) - 1 - i_go) / fs, 3) if data and data[0] else None}
    return {"sensors": out, "fs": fs, "t0": t0, "t0_source": "emg_t0_window[1]" if win[1] is not None else "emg_t0_window[0]",
            "t0_window_ms": (ej.get("sync") or {}).get("emg_t0_window_ms"), "covered_vs_go": covered,
            "params": p, "processing": "mean removed, no filter; RMS of the raw EMG (V -> mV)"}


def trials(root, date, subject):
    """All MVC / RVC trials of a participant (oldest first) with their mvc.json."""
    d = folder_of(root, date, subject)
    out = []
    for mj in sorted(glob.glob(os.path.join(d, "*", "mvc.json"))):
        m = _read_json(mj) or {}
        m["rel"] = os.path.relpath(os.path.dirname(mj), root).replace(os.sep, "/")
        out.append(m)
    out.sort(key=lambda m: m.get("t_created") or 0)
    return out


def references(items, params=None):
    """normalization.json content from trial dicts (trials())."""
    p = check_params(params or {})
    use = [m for m in items if not m.get("excluded") and not m.get("aborted") and (m.get("result") or {}).get("sensors")]
    sensors, tests = {}, {}
    for m in use:
        key = f"{m.get('kind')}:{m.get('test')}"
        t = tests.setdefault(key, {"kind": m.get("kind"), "test": m.get("test"), "name": m.get("name"), "reps": []})
        t["reps"].append(m.get("rep"))
        for lab, r in m["result"]["sensors"].items():
            v = r.get("value_mV")
            if v is None:
                continue
            s = sensors.setdefault(lab, {"mvc_mV": None, "mvc_from": None, "rvc": {}, "rest": [], "tests": {}})
            if m.get("kind") == "REST":
                s["rest"].append(v)
                continue
            s["tests"].setdefault(key, []).append(v)
            if m.get("kind") == "MVC" and (s["mvc_mV"] is None or v > s["mvc_mV"]):
                s["mvc_mV"], s["mvc_from"] = v, {"test": m.get("test"), "rep": m.get("rep"), "rel": m.get("rel")}
            if m.get("kind") == "RVC":
                s["rvc"].setdefault(m.get("test"), []).append(v)
    flags = []
    for lab, s in sensors.items():
        s["rvc"] = {k: {"mean_mV": round(sum(v) / len(v), 6), "n": len(v)} for k, v in s["rvc"].items()}
        r = s.pop("rest")
        s["rest_mV"], s["rest_n"] = (round(sum(r) / len(r), 6), len(r)) if r else (None, 0)
        spread = {}
        for key, v in s.pop("tests").items():
            if len(v) > 1 and max(v) > 0:
                sp = round(100.0 * (max(v) - min(v)) / max(v), 1)
                spread[key] = sp
                if sp > p["spread_pct"]:
                    flags.append({"sensor": lab, "test": key, "spread_pct": sp})
        s["spread_pct"] = spread
    return {"created": time.strftime("%Y-%m-%d %H:%M:%S"), "params": p, "sensors": sensors, "tests": tests,
            "flags": flags, "n_trials": len(use),
            "method": {"mvc": "largest peak moving-window RMS (window_s) over all included MVC reps of all MVC tests",
                       "rvc": "mean over the included reps of each RVC test of the RMS over the hold without rvc_trim_s at both ends",
                       "rest": "rest_mV = mean over the included resting-baseline recordings (step 3 · Calibration) of the RMS over the hold",
                       "processing": "raw Trigno EMG, mean removed, no other filter; values in mV",
                       "source": "Vera-Garcia et al. 2010 J Electromyogr Kinesiol 20:10-16 (several MVC tests, maximum, "
                                 "0.5 s window); report items: Besomi et al. 2020 (CEDE) J Electromyogr Kinesiol 53:102438"}}


def write_references(root, date, subject, params=None):
    d = folder_of(root, date, subject)
    ref = references(trials(root, date, subject), params)
    if not os.path.isdir(d):
        return ref
    recorder.write_json(os.path.join(d, "normalization.json"), ref)
    rvc_keys = sorted({k for s in ref["sensors"].values() for k in s["rvc"]})
    with open(os.path.join(d, "normalization.csv"), "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["sensor", "mvc_mV", "mvc_test", "mvc_rep"] + [f"rvc_{k}_mV" for k in rvc_keys] + ["rest_mV"])
        for lab, s in ref["sensors"].items():
            fr = s["mvc_from"] or {}
            w.writerow([lab, s["mvc_mV"] if s["mvc_mV"] is not None else "", fr.get("test", ""), fr.get("rep", "")]
                       + [s["rvc"].get(k, {}).get("mean_mV", "") for k in rvc_keys]
                       + [s["rest_mV"] if s.get("rest_mV") is not None else ""])
    refresh_trials(root, date, subject, ref)
    return ref


def refresh_trials(root, date, subject, ref):
    """MVC / RVC is recorded after the task trials (step 5): put the current references into every task trial of
    this participant that has EMG (emg_normalization.json), so each trial folder stays self-contained."""
    n, sd = 0, recorder.subject_dir(root, date, subject)
    for d in sorted(glob.glob(os.path.join(sd, "*"))):
        if os.path.basename(d) != FOLDER and os.path.isfile(os.path.join(d, "emg.json")):
            recorder.write_json(os.path.join(d, "emg_normalization.json"), ref)
            n += 1
    return n


# ---------------- cued trials ----------------
class MvcRunner:
    """One cued MVC / RVC repetition at a time, EMG only (delsys.Trigno), on its own thread."""

    def __init__(self, emg, data_dir, log, cfg=None, save=None, busy=None):
        self.emg, self.data_dir, self.log = emg, data_dir, log
        self.save = save or (lambda cfg: None)           # save(cfg) -> settings.json "mvc"
        self.busy = busy or (lambda: None)               # busy() -> text when the IMU side is recording, else None
        cfg = cfg or {}
        try:
            saved = cfg.get("protocol")
            if saved and {str(r.get("key")) for r in saved} == OLD_DEFAULT_KEYS:
                saved = None                             # untouched first default -> the lab's protocol
            if saved and int(cfg.get("rev") or 1) < PROTOCOL_REV:
                saved = upgrade_protocol(saved, int(cfg.get("rev") or 1))
            self.protocol = check_protocol(saved or DEFAULT_PROTOCOL)
        except ValueError:
            self.protocol = check_protocol(DEFAULT_PROTOCOL)
        try:
            self.params = check_params(cfg.get("params") or {})
        except ValueError:
            self.params = dict(DEFAULT_PARAMS)
        self.lock = threading.Lock()
        self.run = None                                  # the trial in progress
        self.last = None                                 # the last trial's outcome
        self.on_phase = None                             # hook(phase, cues) (simulator demo)
        self._abort = threading.Event()
        self._stop = threading.Event()                   # manual rep: Stop pressed

    @property
    def active(self):
        return self.run is not None

    def cfg(self):
        return {"protocol": self.protocol, "params": self.params, "rev": PROTOCOL_REV}

    def set_cfg(self, body):
        if self.active:
            raise RuntimeError("wait for the MVC / RVC trial to finish")
        prot = check_protocol(body["protocol"]) if "protocol" in body else self.protocol
        par = check_params(dict(self.params, **(body.get("params") or {})))
        self.protocol, self.params = prot, par
        self.save(self.cfg())
        return self.cfg()

    def test(self, key):
        if key == REST_TEST["key"]:
            return dict(REST_TEST)
        for t in self.protocol:
            if t["key"] == key:
                return t
        raise ValueError(f"no test '{key}' in the protocol")

    def next_rep(self, date, subject, key):
        d = folder_of(self.data_dir, date, subject)
        subj = recorder.clean_id(subject, "sub01")
        t = self.test(key)
        nums = [int(m.group(1)) for p in glob.glob(os.path.join(d, f"{trial_prefix(subj, t)}_rep*"))
                if (m := re.search(r"_rep(\d+)$", p))]
        return max(nums, default=0) + 1

    def start(self, body):
        with self.lock:
            if self.run is not None:
                raise RuntimeError("an MVC / RVC trial is running")
            why = self.busy()
            if why:
                raise RuntimeError(why)
            if self.emg.take:
                raise RuntimeError("the EMG is recording a trial")
            t = self.test(str(body.get("test", "")))
            if t["kind"] == "REST" and body.get("hold_s"):
                t["hold_s"] = round(_num(body["hold_s"], 3, 120, "resting baseline (s)"), 1)
            date, subject = recorder.date_id(body.get("date")), recorder.clean_id(body.get("subject"), "sub01")
            rep = int(body.get("rep") or self.next_rep(date, subject, t["key"]))
            d = folder_of(self.data_dir, date, subject)
            os.makedirs(d, exist_ok=True)
            while True:
                name = f"{trial_prefix(subject, t)}_rep{rep:02d}"
                folder = os.path.join(d, name)
                if not os.path.exists(folder):
                    break
                rep += 1
            os.makedirs(folder)
            self._abort.clear()
            self._stop.clear()
            manual = t["kind"] != "REST" and bool(self.params.get("manual", 1))
            self.run = {"phase": "starting", "manual": manual, "folder": folder, "name": name, "rel": os.path.relpath(folder, self.data_dir).replace(os.sep, "/"),
                        "kind": t["kind"], "test": t["key"], "test_name": t["name"], "rep": rep, "reps": t["reps"],
                        "hold_s": t["hold_s"], "pre_s": self.params["pre_s"] if t["kind"] != "REST" else 1.0,
                        "post_s": self.params["post_s"] if t["kind"] != "REST" else 0.2,
                        "date": date, "subject": subject, "cues": {}, "t_phase": time.time(), "t_phase_end": None}
            meta = {"kind": t["kind"], "test": t["key"], "name": t["name"], "rep": rep, "protocol": t,
                    "params": dict(self.params), "date": date, "subject": subject, "trial": name,
                    "created": time.strftime("%Y-%m-%d %H:%M:%S"), "t_created": time.time(), "cues": {},
                    "excluded": False, "aborted": False, "manual": manual, "imu": "not recorded (EMG-only normalization trial)"}
            recorder.write_json(os.path.join(folder, "mvc.json"), meta)
        threading.Thread(target=self._go, args=(meta,), daemon=True, name="mvc").start()
        return {"ok": True, "rel": self.run["rel"], "name": name, "rep": rep}

    def abort(self):
        if not self.run:
            raise RuntimeError("no MVC / RVC trial is running")
        self._abort.set()
        self._stop.set()
        return {"ok": True}

    def stop(self):
        """Manual rep: end the recording now and keep it (abort() discards it from the references)."""
        r = self.run
        if not r:
            raise RuntimeError("no MVC / RVC trial is running")
        if not r.get("manual"):
            raise RuntimeError("this recording stops by itself")
        if r["phase"] != "go":
            raise RuntimeError("the recording has not started yet" if r["phase"] == "starting" else "already stopping")
        self._stop.set()
        return {"ok": True}

    def _phase(self, name, secs):
        r = self.run
        now = time.time()
        r["cues"][name] = now
        r["phase"], r["t_phase"], r["t_phase_end"] = name, now, (now + secs if secs is not None else None)
        if self.on_phase:
            try:
                self.on_phase(name, dict(r["cues"]))
            except Exception:  # noqa: BLE001
                pass
        if secs:
            self._abort.wait(secs)

    def _go(self, meta):
        r = self.run
        folder = r["folder"]
        emg_started = False
        err = None
        try:
            self.emg.start(folder, {"trial": r["name"], "subject": r["subject"], "task": f"{r['kind'].lower()}-{r['test']}",
                                    "date": r["date"], "trialno": f"{r['rep']:02d}"})
            emg_started = True
            if r["manual"]:                              # Start -> Stop by hand: the whole recording is the contraction
                if not self._abort.is_set():
                    self._phase("go", None)
                    self._stop.wait(MAX_MANUAL_S)
                if not self._abort.is_set():
                    r["cues"]["relax"] = time.time()
            else:
                if not self._abort.is_set():
                    self._phase("ready", r["pre_s"])
                if not self._abort.is_set():
                    self._phase("go", r["hold_s"])
                if not self._abort.is_set():
                    self._phase("relax", r["post_s"])
            r["cues"]["end"] = time.time()
        except Exception as e:  # noqa: BLE001
            err = str(e)
        r["phase"], r["t_phase_end"] = "saving", None
        if self.on_phase:
            try:
                self.on_phase("saving", dict(r["cues"]))
            except Exception:  # noqa: BLE001
                pass
        stop = None
        if emg_started:
            try:
                stop = self.emg.stop()
            except Exception as e:  # noqa: BLE001
                err = err or f"EMG stop failed: {e}"
        aborted = self._abort.is_set() or "relax" not in r["cues"]
        meta.update(cues=r["cues"], aborted=aborted, excluded=aborted)
        if stop:
            meta["emg"] = {"files": stop.get("files"), "samples": stop.get("samples"),
                           "t0_window_ms": (stop.get("sync") or {}).get("emg_t0_window_ms")}
        result = None
        if emg_started and not aborted and not err:
            try:
                result = analyze_into(folder, meta, self.params)
            except Exception as e:  # noqa: BLE001
                err = f"analysis failed: {e}"
        if err:
            meta["error"] = err
        if not emg_started:                              # nothing recorded: no folder left behind
            _remove(folder)
        else:
            recorder.write_json(os.path.join(folder, "mvc.json"), meta)
            write_references(self.data_dir, r["date"], r["subject"], self.params)
        out = {"rel": r["rel"] if emg_started else None, "name": r["name"], "kind": r["kind"], "test": r["test"],
               "rep": r["rep"], "aborted": aborted, "error": err, "result": result, "t_end": time.time(),
               "rest_s": self.test(r["test"])["rest_s"] if any(t["key"] == r["test"] for t in self.protocol) else 0}
        lvl = "warn" if err or aborted else "ok"
        self.log(lvl, f"{r['kind']} {r['test_name']} rep {r['rep']}: " + (err or ("aborted" if aborted else "saved " + r["rel"])), "mvc")
        with self.lock:
            self.last, self.run = out, None
        if self.on_phase:
            try:
                self.on_phase("idle", {})
            except Exception:  # noqa: BLE001
                pass

    def snapshot(self):
        r = self.run
        now = time.time()
        cur = None
        if r:
            cur = {k: r[k] for k in ("phase", "name", "rel", "kind", "test", "test_name", "rep", "reps", "hold_s", "pre_s", "post_s", "manual")}
            cur["left_s"] = round(r["t_phase_end"] - now, 2) if r.get("t_phase_end") else None
            cur["elapsed_s"] = round(now - r["t_phase"], 2)
        return {"run": cur, "last": self.last, "now": now}


def analyze_into(folder, meta, params):
    """analyze() and keep the result in meta (written by the caller)."""
    meta["cues"] = meta.get("cues") or {}
    recorder.write_json(os.path.join(folder, "mvc.json"), meta)
    res = analyze(folder, params)
    meta["result"] = res
    return res


def set_excluded(root, rel, excluded, params=None):
    folder = os.path.normpath(os.path.join(root, rel))
    if not folder.startswith(os.path.normpath(root) + os.sep) or os.sep + FOLDER + os.sep not in folder + os.sep:
        raise ValueError("not an MVC / RVC trial")
    mj = os.path.join(folder, "mvc.json")
    m = _read_json(mj)
    if not m:
        raise ValueError("not an MVC / RVC trial")
    if m.get("aborted") and not excluded:
        raise ValueError("an aborted trial stays excluded")
    m["excluded"] = bool(excluded)
    recorder.write_json(mj, m)
    return write_references(root, m.get("date"), m.get("subject"), params)


def overview(root, date, subject, runner):
    items = trials(root, date, subject)
    d = folder_of(root, date, subject)
    return {"cfg": runner.cfg(), "trials": [{k: m.get(k) for k in ("rel", "trial", "kind", "test", "name", "rep", "created",
                                                                    "excluded", "aborted", "error", "result")} for m in items],
            "references": references(items, runner.params), "folder": d,
            "saved": os.path.isfile(os.path.join(d, "normalization.json")),
            "next_rep": {t["key"]: runner.next_rep(date, subject, t["key"]) for t in runner.protocol + [REST_TEST]},
            "rest_test": REST_TEST}


def _remove(d):
    try:
        for fn in os.listdir(d):
            os.remove(os.path.join(d, fn))
        os.rmdir(d)
    except OSError:
        pass


def copy_into_trial(root, date, subject, trial_dir):
    """A task trial with EMG: keep this participant's references with it (emg_normalization.json)."""
    src = os.path.join(folder_of(root, date, subject), "normalization.json")
    if os.path.isfile(src):
        ref = _read_json(src)
        if ref is not None:
            recorder.write_json(os.path.join(trial_dir, "emg_normalization.json"), ref)
            return True
    return False


if __name__ == "__main__":                            # recompute one participant: python mvc.py <data> <date> <subject>
    import sys
    print(json.dumps(write_references(sys.argv[1], sys.argv[2], sys.argv[3]), indent=1))
