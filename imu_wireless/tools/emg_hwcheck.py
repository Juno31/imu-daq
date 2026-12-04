"""Hardware check of the Delsys EMG recording (host/delsys.py) against a real Trigno Control Utility, no IMU board.

    python tools/emg_hwcheck.py [--host 127.0.0.1] [--secs 10] [--trials 3] [--out FOLDER]

For each trial: START, record --secs, STOP, exactly as a GUI trial does, into FOLDER/hwcheck_NN/. Then checks
  H1  every byte received is a whole sample (no partial sample left), on both ports
  H2  sample counts agree with the recording time: EMG / AUX samples / (last - first arrival) within 1 % of the rate
  H3  emg.csv / emg_aux.csv rows = samples in emg.json, t_s = sample / fs, no NaN
  H4  sync window: START answer time, first data after the answer, window width
  H5  per active sensor: EMG RMS (V) and AUX channel means, to see that real data comes through
and prints one JSON report (also FOLDER/hwcheck_report.json). Close EMGworks first.
"""
import argparse
import csv
import json
import math
import os
import sys
import tempfile
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "host"))
import delsys  # noqa: E402


def check_trial(t, folder, secs):
    os.makedirs(folder, exist_ok=True)
    b0 = {k: p.bytes for k, p in t.data.items()}
    st = t.start(folder)
    time.sleep(secs)
    out = t.stop()
    meta = json.load(open(os.path.join(folder, "emg.json"), encoding="utf-8"))
    r = {"folder": folder, "start_answer_ms": round(1000 * (st["t_start_ack"] - st["t_start_sent"]), 1),
         "first_data_after_answer_ms": round(1000 * (st["t_first_emg"] - st["t_start_ack"]), 1),
         "stop_answer_ms": (round(1000 * (out["res"]["t_stop_ack"] - out["res"]["t_stop_sent"]), 1)
                            if out["res"].get("t_stop_ack") else None),
         "samples": out["samples"], "measured_on_pc_clock": meta.get("measured_on_pc_clock"),
         "window_ms": meta["sync"]["emg_t0_window_ms"],
         "t0_latest_after_answer_ms": meta["sync"].get("emg_t0_latest_after_ack_ms")}
    # H1
    r["H1_whole_samples"] = all((p.bytes - b0[k]) % p.width == 0 and not p.rest for k, p in t.data.items())
    # H2
    h2 = {}
    for k, fs in (("emg", meta["rates"]["emg_hz"]), ("aux", meta["rates"]["aux_hz"])):
        m = (meta.get("measured_on_pc_clock") or {}).get(k + "_hz")
        h2[k] = {"nominal_hz": fs, "pc_clock_hz": m, "dev_pct": round(100 * (m - fs) / fs, 3) if m and fs else None}
    r["H2_rates"] = h2
    r["H2_ok"] = all(v["dev_pct"] is not None and abs(v["dev_pct"]) < 1.0 for v in h2.values())
    # H3 / H5
    names = meta.get("names") or {}
    active = [s["slot"] for s in meta["sensors"] if s.get("paired") and s.get("active")]
    h3, h5 = True, {}
    for key in ("emg", "aux"):
        fn = (meta.get("files") or {}).get(key)
        if not fn:
            continue
        with open(os.path.join(folder, fn), newline="") as f:
            rd = csv.reader(f)
            head = next(rd)
            fs = meta["rates"][key + "_hz"]
            n, sums, sq = 0, [0.0] * (len(head) - 2), [0.0] * (len(head) - 2)
            for row in rd:
                if int(row[0]) != n or abs(float(row[1]) - n / fs) > 1e-5:
                    h3 = False
                v = [float(x) for x in row[2:]]
                if any(math.isnan(x) for x in v):
                    h3 = False
                for i, x in enumerate(v):
                    sums[i] += x
                    sq[i] += x * x
                n += 1
        if n != meta["samples"][key]:
            h3 = False
        for i, h in enumerate(head[2:]):
            slot = next((s for s in active if h.startswith((names.get(str(s)) or f"S{s}") + "_")), None)
            if slot is None or not n:
                continue
            if key == "emg":
                h5[h] = {"rms_V": round(math.sqrt(sq[i] / n), 9)}
            else:
                h5[h] = {"mean": round(sums[i] / n, 5)}
    r["H3_ok"] = h3
    r["H5_active_sensors"] = active
    r["H5_channels"] = h5
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--ports", default="50040,50043,50044", help="command, EMG, AUX ports")
    ap.add_argument("--secs", type=float, default=10.0)
    ap.add_argument("--trials", type=int, default=3)
    ap.add_argument("--out", default=os.path.join(tempfile.gettempdir(), "emg_hwcheck"))
    a = ap.parse_args()
    t = delsys.Trigno(lambda lvl, txt, src="emg": print(f"[{lvl}] {txt}"), {"enabled": True, "host": a.host},
                      ports=tuple(int(x) for x in a.ports.split(",")))
    snap = t.connect()
    rep = {"sdk_version": snap["version"], "base": snap["base"], "rates": snap["rates"],
           "sensors": [s for s in snap["sensors"] if s["paired"]], "trials": []}
    for k in range(a.trials):
        rep["trials"].append(check_trial(t, os.path.join(a.out, f"hwcheck_{k + 1:02d}"), a.secs))
        time.sleep(1.0)
    t.shutdown()
    with open(os.path.join(a.out, "hwcheck_report.json"), "w", encoding="utf-8") as f:
        json.dump(rep, f, indent=1)
    print(json.dumps(rep, indent=1))


if __name__ == "__main__":
    main()
