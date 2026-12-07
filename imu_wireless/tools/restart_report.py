"""Why did the IMUs restart? A report from data/imu_restart_log*.csv (the GUI server writes it; firmware 2.4+).

Rows close together in time (RESTART_INCIDENT_S, 3 s) are one INCIDENT: one physical event usually shows as several
rows (lost, back / restarted, the IMU's reset cause, a bus freed, the Teensy's start). Each incident gets a class:

  teensy_power     the Teensy started from power-up in this incident (SRC_SRSR 0x1: supply, reset pin or an upload)
  bus_power        2+ IMUs of one bus restarted by themselves (reset=self / IMU says power-on reset): the power or GND
                   path all of them share (Teensy -> mux cable, connectors, mux board)
  imu_power        one IMU restarted by itself: its own cable / connector, or its board
  mux_unreachable  the mux did not answer while the IMUs were down (firmware 2.7 nomux > 0): Teensy -> mux cable / mux
  imu_unreachable  the mux answered but the IMU did not (2.7 noimu > 0, nomux = 0), heading kept: mux -> IMU cable
  data_contact     every IMU came back with its heading (no reset): an SDA / SCL contact or a stuck bus, power was fine
  supply_dip       the optional supply wire saw the mux's 3.3 V dip (firmware 2.7 "@vdip")
  reset_by_board   the board reset an IMU (it did not come back by itself in time)
  lost_unresolved  IMUs lost and not back within the incident (old logs: often the Teensy restarted right after)
  other

The Teensy's start is logged when its first status arrives, often 15-30 s after it happened; with firmware 2.7 rows
carry teensy_up_s, so the start is placed at pc_time - up_s. For older rows it is placed at the "freed at power-up"
bus row that came before it, if any.

    python tools/restart_report.py                      (from imu_wireless/: every imu_restart_log*.csv in data/)
    python tools/restart_report.py --day 2026-12-07 --csv data/restart_incidents.csv
    python tools/restart_report.py --since "2026-12-07 17:30" --until "2026-12-07 19:00" --list

Standard library only. It only reads the logs (and writes --csv if asked).
"""
import argparse
import collections
import csv
import glob
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(os.path.dirname(HERE), "data")
INCIDENT_S = 3.0
BUS = {"T1": "A", "T7": "A", "T12": "A", "L3": "B", "L5": "B", "S2": "B"}


def num(x, default=None):
    try:
        return float(x)
    except (TypeError, ValueError):
        return default


def load(paths, since=None, until=None, day=None):
    rows = []
    for p in paths:
        with open(p, encoding="utf-8", newline="") as f:
            for r in csv.DictReader(f):
                t = num(r.get("pc_time_s"))
                if t is None:
                    continue
                r["_t"] = t
                ts = r.get("time", "")
                if day and not ts.startswith(day):
                    continue
                if since and ts < since:
                    continue
                if until and ts > until:
                    continue
                rows.append(r)
    rows.sort(key=lambda r: r["_t"])
    return rows


def boot_time(r, rows, i):
    """When the Teensy really started, for a teensy_boot row."""
    up = num(r.get("teensy_up_s"))
    if up is not None and up < 600:
        return r["_t"] - up
    for j in range(i - 1, -1, -1):                     # the start-up bus check row before it
        q = rows[j]
        if r["_t"] - q["_t"] > 40:
            break
        if q["kind"] == "bus" and "at power-up" in (q.get("note") or ""):
            return q["_t"]
    return r["_t"]


def incidents(rows):
    """Group rows into incidents; teensy_boot rows are placed at their real start time first."""
    ev = []
    for i, r in enumerate(rows):
        t = boot_time(r, rows, i) if r["kind"] == "teensy_boot" else r["_t"]
        ev.append((t, r))
    ev.sort(key=lambda x: x[0])
    groups, cur, last = [], [], None
    for t, r in ev:
        if r["kind"] == "radio":                         # radio rows only give context; they never start an incident
            if cur and last is not None and t - last <= INCIDENT_S:
                cur.append((t, r))
            continue
        if cur and t - last > INCIDENT_S:
            groups.append(cur)
            cur = []
        cur.append((t, r))
        last = t
    if cur:
        groups.append(cur)
    return groups


def classify(g):
    rs = [r for _, r in g]
    kinds = collections.Counter(r["kind"] for r in rs)
    restarted = [r for r in rs if r["kind"] == "imu_restart"]
    back = [r for r in rs if r["kind"] == "imu_back" and r.get("cause") != "boot"]
    power_imus = {r["target"] for r in restarted if r.get("reset_by") == "self"}
    power_imus |= {r["target"] for r in rs if r["kind"] == "imu_cause" and r.get("imu_reset_cause") == "1"}
    power_imus |= {r["target"] for r in rs if r["kind"] == "imu_lost" and r.get("cause") == "selfreset"}
    nomux = sum(int(num(r.get("nomux"), 0)) for r in rs)
    noimu = sum(int(num(r.get("noimu"), 0)) for r in rs)
    host = {r["target"] for r in restarted if r.get("reset_by") == "host"}
    buses = collections.Counter(BUS.get(n, "?") for n in power_imus)
    if kinds["teensy_boot"]:
        cls = "teensy_power"
    elif kinds["vdip"]:
        cls = "supply_dip"
    elif any(c >= 2 for c in buses.values()):
        cls = "bus_power"
    elif power_imus:
        cls = "imu_power"
    elif nomux:
        cls = "mux_unreachable"
    elif noimu and back:
        cls = "imu_unreachable"
    elif back and not restarted:
        cls = "data_contact"
    elif host:
        cls = "reset_by_board"
    elif kinds["imu_lost"]:
        cls = "lost_unresolved"
    else:
        cls = "other"
    lost = sorted({r["target"] for r in rs if r["kind"] in ("imu_lost", "imu_restart", "imu_back") and r.get("cause") != "boot"},
                  key=lambda n: list(BUS).index(n) if n in BUS else 99)
    kept_boot = sorted({r["target"] for r in rs if r["kind"] == "imu_back" and r.get("cause") == "boot"})
    first = g[0][1]
    phase = next((r.get("cal_phase") for r in rs if r.get("cal_phase")), "")
    if not phase:
        phase = "recording" if any(r.get("recording") for r in rs) else ""
    return {
        "start": first["time"] if first["kind"] != "teensy_boot" else first["time"] + " (boot logged)",
        "pc_time_s": f"{g[0][0]:.1f}", "class": cls,
        "bus": "/".join(sorted({BUS.get(n, "?") for n in (lost or power_imus)})) or "-",
        "imus": " ".join(lost) or "-",
        "heading_lost": " ".join(sorted({r["target"] for r in restarted})) or "-",
        "kept_through_boot": " ".join(kept_boot) or "-",
        "imu_says": " ".join(f"{r['target']}:{r.get('cause')}" for r in rs if r["kind"] == "imu_cause") or "-",
        "nomux": nomux, "noimu": noimu,
        "vmin_mv": min([int(num(r.get(k))) for r in rs for k in ("vmin_a_mv", "vmin_b_mv", "dip_min_mv")
                        if num(r.get(k)) is not None], default=""),
        "radio": " ".join(r.get("note", "") for r in rs if r["kind"] == "radio") or "-",
        "phase": phase or "-", "recording": next((r["recording"] for r in rs if r.get("recording")), ""),
        "fw": next((r["fw"] for r in rs if r.get("fw")), ""), "rows": len(rs),
    }


ADVICE = {
    "teensy_power": "the Teensy itself lost power or was reset: battery / power switch / VIN wiring, or a short / "
                    "inrush on a bus that pulled its 3.3 V down (look at which bus lost its IMUs at the same moment)",
    "bus_power": "the power or GND path shared by that bus: Teensy -> mux cable and its connectors, the mux board's "
                 "3.3 V / GND pads",
    "imu_power": "that IMU's own cable / connector, or its board",
    "mux_unreachable": "Teensy -> mux cable (SDA / SCL / power) or the mux",
    "imu_unreachable": "mux -> IMU cable or connector",
    "data_contact": "an SDA / SCL contact or a stuck bus; the supply was fine (heading kept)",
    "supply_dip": "the mux's supply dipped: power / GND contact on that bus",
    "reset_by_board": "the IMU did not come back by itself in time; see the rows for why",
    "lost_unresolved": "see the next incident (often a Teensy start logged up to 30 s later by older servers)",
    "other": "",
}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("logs", nargs="*", help="CSV files (default: data/imu_restart_log*.csv)")
    ap.add_argument("--day", help="only rows of this day, e.g. 2026-12-07")
    ap.add_argument("--since", help='"YYYY-MM-DD HH:MM[:SS]" (PC local time, as in the log)')
    ap.add_argument("--until")
    ap.add_argument("--list", action="store_true", help="print every incident")
    ap.add_argument("--csv", help="write the incident table to this file")
    a = ap.parse_args(argv)
    paths = a.logs or sorted(glob.glob(os.path.join(DATA, "imu_restart_log*.csv")))
    if not paths:
        print("no imu_restart_log*.csv found in", DATA)
        return 1
    rows = load(paths, a.since, a.until, a.day)
    if not rows:
        print("no rows in that time range")
        return 1
    inc = [classify(g) for g in incidents(rows)]
    inc = [x for x in inc if not (x["class"] == "other" and x["imus"] == "-")]   # lone context rows
    print(f"{len(rows)} rows, {rows[0]['time']} .. {rows[-1]['time']}, from {', '.join(os.path.basename(p) for p in paths)}")
    print(f"{len(inc)} incidents\n")

    by_cls = collections.Counter(x["class"] for x in inc)
    by_phase = collections.defaultdict(collections.Counter)
    for x in inc:
        by_phase[x["class"]][x["phase"]] += 1
    phases = sorted({x["phase"] for x in inc})
    print("Incidents by class and calibration phase (phase column needs the GUI server of 2026-12-08 or later):")
    print(f"  {'class':<16}{'total':>6}  " + "  ".join(f"{p:>11}" for p in phases))
    for c, n in by_cls.most_common():
        print(f"  {c:<16}{n:>6}  " + "  ".join(f"{by_phase[c][p]:>11}" for p in phases))
    print()

    heading = collections.Counter()
    selfr = collections.Counter()
    for r in rows:
        if r["kind"] == "imu_restart":
            heading[r["target"]] += 1
            if r.get("reset_by") == "self":
                selfr[r["target"]] += 1
    print("Heading lost per IMU (restarted by itself / total):")
    for n in sorted(heading, key=lambda n: list(BUS).index(n) if n in BUS else 99):
        print(f"  {n:<4} bus {BUS.get(n, '?')}: {selfr[n]:>4} / {heading[n]}")
    causes = collections.Counter((r["target"], r.get("cause")) for r in rows if r["kind"] == "imu_cause")
    if causes:
        print("What the IMUs said about their last start (firmware 2.7):")
        for (n, c), k in sorted(causes.items()):
            print(f"  {n:<4} {c:<10} {k}")
    print()
    print("Where to look:")
    for c, _ in by_cls.most_common():
        if ADVICE.get(c):
            print(f"  {c}: {ADVICE[c]}")

    if a.list:
        print("\nIncidents:")
        for x in inc:
            print(f"  {x['start']}  {x['class']:<15} bus {x['bus']:<3} IMUs {x['imus']:<12} heading lost {x['heading_lost']:<12}"
                  f" kept@boot {x['kept_through_boot']:<10} says {x['imu_says']:<14} nomux {x['nomux']} noimu {x['noimu']}"
                  f" vmin {x['vmin_mv'] or '-'} radio {x['radio']} phase {x['phase']} {x['recording']}")
    if a.csv:
        with open(a.csv, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=list(inc[0].keys()))
            w.writeheader()
            w.writerows(inc)
        print("\nincident table written to", a.csv)
    return 0


if __name__ == "__main__":
    sys.exit(main())
