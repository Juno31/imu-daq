"""Keeps the data dictionary (docs/data_dictionary.csv, docs/data_dictionary.md) tied to the code and to real recordings.

docs/data_dictionary.csv is the source: one row per column / JSON key of every file a recording holds. Its
"source" column names, for every row, the code that writes that value as  <file>::<text on that line>  (several
separated by " | "). This script finds those lines, so the dictionary can cite file:line and notices when the code moved.

  python tools/data_dictionary.py --update          find the cited lines again, rewrite the "source_lines" column
                                                    and the tables in docs/data_dictionary.md
  python tools/data_dictionary.py --check           nothing is written; exit 1 when a cited text is no longer in
                                                    the code, or the csv / md are not up to date
  python tools/data_dictionary.py --data <folder>   compare with recordings (the data folder, or one trial): every
                                                    csv column, every top-level JSON key and every events.csv kind
                                                    found must be in the dictionary; lists the dictionary rows
                                                    that no file there shows

Field names use placeholders: <IMU> <UP> <LO> <JOINT> <TEST> <CAM> <KIND> <PAIR> (letters and digits) and <SENSOR>
(any text). Standard library only.
"""
import argparse
import csv
import glob
import json
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
CSV_PATH = os.path.join(ROOT, "docs", "data_dictionary.csv")
MD_PATH = os.path.join(ROOT, "docs", "data_dictionary.md")
COLS = ["file", "field", "type", "unit", "description", "rate_or_time_base", "source", "source_lines", "basis"]
BEGIN, END = "<!-- BEGIN GENERATED TABLES (tools/data_dictionary.py --update) -->", "<!-- END GENERATED TABLES -->"
ALL_OF = {"(all imu.csv columns)": "imu.csv", "(all source columns)": "imu.csv"}


def read_rows():
    with open(CSV_PATH, newline="", encoding="utf-8") as f:
        return [{c: r.get(c, "") or "" for c in COLS} for r in csv.DictReader(f)]


def write_rows(rows):
    with open(CSV_PATH, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, COLS, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)


def sources(row):
    """[(file, text)] of a row's "source" column."""
    out = []
    for part in row["source"].split(" | "):
        if part.strip():
            path, _, text = part.partition("::")
            out.append((path.strip(), text))
    return out


_lines = {}


def find_line(path, text):
    """1-based number of the first line of path that contains text, or None."""
    if path not in _lines:
        try:
            with open(os.path.join(ROOT, path), encoding="utf-8") as f:
                _lines[path] = f.read().split("\n")
        except OSError:
            _lines[path] = None
    for i, line in enumerate(_lines[path] or [], 1):
        if text in line:
            return i
    return None


def resolve(rows):
    """Fill row["_src"] = [(file, line)]; returns the list of problems (cited text not found)."""
    bad = []
    for r in rows:
        r["_src"] = []
        if not sources(r):
            bad.append(f"{r['file']} / {r['field']}: no source")
        for path, text in sources(r):
            n = find_line(path, text)
            if n is None:
                bad.append(f"{r['file']} / {r['field']}: not found in {path}: {text!r}")
            else:
                r["_src"].append((path, n))
        r["_lines"] = "; ".join(f"{p}:{n}" for p, n in r["_src"])
    return bad


# ---------------- docs/data_dictionary.md tables ----------------
def _cell(s):
    return s.replace("|", "\\|").replace("<", "&lt;").replace(">", "&gt;")


def tables(rows):
    out, files = [], []
    for r in rows:
        if r["file"] not in files:
            files.append(r["file"])
    for fn in files:
        out += ["", f"#### `{fn}`", "", "| Field | Type | Unit | Meaning | Rate / time base | Written by | Basis |", "|---|---|---|---|---|---|---|"]
        for r in rows:
            if r["file"] != fn:
                continue
            src = "<br>".join(f"[{os.path.basename(p)}:{n}](../{p}#L{n})" for p, n in r["_src"])
            field = "<br>".join(f"`{x.strip()}`" for x in r["field"].split(", "))
            out.append(f"| {field} | {_cell(r['type'])} | {_cell(r['unit'])} | {_cell(r['description'])} | "
                       f"{_cell(r['rate_or_time_base'])} | {src} | {r['basis']} |")
    return "\n".join(out) + "\n"


def md_with(rows):
    with open(MD_PATH, encoding="utf-8") as f:
        text = f.read()
    a, b = text.index(BEGIN) + len(BEGIN), text.index(END)
    return text[:a] + "\n" + tables(rows) + "\n" + text[b:]


# ---------------- compare with recordings ----------------
PLACE = {"<SENSOR>": r".+?", "<N>": r"\d+"}


def pattern(name):
    """Field name with placeholders -> regular expression."""
    parts = re.split(r"(<[A-Za-z]+>)", name.strip())
    return re.compile("^" + "".join(PLACE.get(p, r"[A-Za-z0-9]+") if re.fullmatch(r"<[A-Za-z]+>", p) else re.escape(p)
                                    for p in parts) + "$")


def fields_of(rows, fn):
    """[(regex, row)] for the csv columns of dictionary file fn; ("kind", value) rows are left out."""
    out = []
    for r in rows:
        if r["file"] != fn:
            continue
        if r["field"] in ALL_OF:
            out += fields_of(rows, ALL_OF[r["field"]])
        elif not r["field"].startswith("kind = "):
            out += [(pattern(x), r) for x in r["field"].split(", ")]
    return out


def keys_of(rows, fn):
    """Top-level JSON keys the dictionary names for file fn -> its rows; None = any key (a name that is a placeholder)."""
    out = {}
    for r in rows:
        if r["file"] != fn:
            continue
        for x in r["field"].split(", "):
            x = x.strip()
            if x.startswith(("(", ".")):
                continue
            k = x.split(".")[0].split("[")[0]
            out.setdefault(None if k.startswith("<") else k, []).append(r)
    return out


def dict_file(path, emg_names):
    """Dictionary file name for a file found on disk, or None when the dictionary does not cover it."""
    base, parent = os.path.basename(path), os.path.basename(os.path.dirname(path))
    if base in emg_names:
        return emg_names[base]
    if re.fullmatch(r"sd_TRIAL\d+\.CSV", base):
        return "sd_TRIALnnn.CSV"
    if re.fullmatch(r"imu_restart_log(_until_\d+_\d+)?\.csv", base):
        return "data/imu_restart_log.csv"
    if base == "imu_starts.json":
        return "data/imu_starts.json"
    if parent == "link_tests":
        return "data/link_tests/<time>.json"
    if parent == "video" and base in ("video.json", "sync.json", "sync_tap.json"):
        return "video/" + base
    if parent in ("video", "h264") and base.lower().endswith(".mp4"):
        return "video/<trial>_<CAM>.mp4"
    if base in ("session_info_last.json", "spine_cal_last.json"):
        return "data/session_info_last.json, data/spine_cal_last.json"
    if base == "participants.xlsx":
        return "data/participants.xlsx"
    return base


def check_data(rows, folder):
    known = {r["file"] for r in rows}
    seen, unknown, files, skipped = set(), {}, {}, {}
    kinds = {v.strip(): r for r in rows if r["file"] == "events.csv" and r["field"].startswith("kind = ")
             for v in r["field"][7:].split(",")}
    for d, _sub, names in os.walk(folder):
        emg = {}
        if "emg.json" in names:
            try:
                with open(os.path.join(d, "emg.json"), encoding="utf-8") as f:
                    fl = json.load(f).get("files") or {}
                emg = {fl[k]: v for k, v in (("emg", "<emg>.csv"), ("aux", "<emg>_aux.csv"), ("timing", "<emg>_timing.csv")) if fl.get(k)}
            except (OSError, ValueError):
                pass
        for nm in names:
            p = os.path.join(d, nm)
            fn = dict_file(p, emg)
            low = nm.lower()
            if fn not in known and low.endswith(".txt"):       # the operator's own notes
                continue
            if fn not in known:
                skipped[fn] = skipped.get(fn, 0) + 1
                continue
            files[fn] = files.get(fn, 0) + 1
            whole = [r for r in rows if r["file"] == fn and r["field"].startswith("(")]   # rows about the file as a whole
            seen.update((fn, r["field"]) for r in whole if r["field"] not in ALL_OF)
            if not low.endswith((".csv", ".json")) or (whole and low.endswith(".json")):
                continue
            if low.endswith(".csv"):
                with open(p, newline="", encoding="utf-8", errors="replace") as f:
                    rd = csv.reader(f)
                    head = next(rd, [])
                    ki = head.index("kind") if fn == "events.csv" and "kind" in head else None
                    vals = {r[ki] for r in rd if len(r) > ki} if ki is not None else set()   # only events.csv is read to its end
                pats = fields_of(rows, fn)
                for h in head:
                    hit = next((r for rx, r in pats if rx.match(h)), None)
                    if hit is None:
                        unknown.setdefault(f"{fn}: column {h}", p)
                    else:
                        seen.add((hit["file"], hit["field"]))
                        if fn != hit["file"]:                                     # counted for "(all imu.csv columns)" too
                            seen.update((r["file"], r["field"]) for r in rows if r["file"] == fn and r["field"] in ALL_OF)
                for v in vals:
                    if v in kinds:
                        seen.add((kinds[v]["file"], kinds[v]["field"]))
                    else:
                        unknown.setdefault(f"events.csv: kind {v}", p)
            else:
                try:
                    with open(p, encoding="utf-8") as f:
                        data = json.load(f)
                except (OSError, ValueError):
                    unknown.setdefault(f"{fn}: not readable as JSON", p)
                    continue
                ks = keys_of(rows, fn)
                if not isinstance(data, dict):
                    continue
                for k in data:
                    hit = ks.get(k) or ks.get(None)
                    if hit is None:
                        unknown.setdefault(f"{fn}: key {k}", p)
                    else:
                        seen.update((fn, r["field"]) for r in hit)
    not_seen = [r for r in rows if (r["file"], r["field"]) not in seen]
    return {"files": files, "unknown": unknown, "not_seen": not_seen, "skipped": skipped}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--update", action="store_true")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--data")
    a = ap.parse_args(argv)
    rows = read_rows()
    bad = resolve(rows)
    for b in bad:
        print("SOURCE NOT FOUND:", b)
    if a.update:
        for r in rows:
            r["source_lines"] = r["_lines"]
        write_rows([{c: r[c] for c in COLS} for r in rows])
        text = md_with(rows)
        with open(MD_PATH, "w", encoding="utf-8", newline="\n") as f:
            f.write(text)
        print(f"updated {len(rows)} rows, {os.path.relpath(CSV_PATH, ROOT)} and {os.path.relpath(MD_PATH, ROOT)}")
    stale = [r for r in rows if r["source_lines"] != r["_lines"]]
    if a.check:
        with open(MD_PATH, encoding="utf-8") as f:
            md_ok = f.read() == md_with(rows)
        for r in stale:
            print(f"LINE MOVED: {r['file']} / {r['field']}: {r['source_lines']} -> {r['_lines']}")
        if not md_ok:
            print("docs/data_dictionary.md tables are not up to date")
        if stale or not md_ok:
            print("run: python tools/data_dictionary.py --update")
        print(f"{len(rows)} rows, {sum(len(r['_src']) for r in rows)} citations, {len(bad)} not found, {len(stale)} moved")
    if a.data:
        res = check_data(rows, a.data)
        print("files compared:", ", ".join(f"{k} x{v}" for k, v in sorted(res["files"].items())))
        if res["skipped"]:
            print("files the dictionary does not cover:", ", ".join(f"{k} x{v}" for k, v in sorted(res["skipped"].items())))
        for k, p in sorted(res["unknown"].items()):
            print("NOT IN THE DICTIONARY:", k, "  (first seen in", p + ")")
        for r in res["not_seen"]:
            print("not in these recordings:", r["file"], "/", r["field"])
        print(f"{len(res['unknown'])} not in the dictionary, {len(res['not_seen'])} dictionary rows not seen")
        return 1 if res["unknown"] or bad else 0
    return 1 if bad or (a.check and (stale or not md_ok)) else 0


if __name__ == "__main__":
    sys.exit(main())
