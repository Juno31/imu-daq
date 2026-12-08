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
                                                    that no file there shows. Add  --system wired  for a folder
                                                    of the wired system (the top-level data/).
  python tools/data_dictionary.py --xlsx            write docs/data_dictionary.xlsx from the csv (needs openpyxl)
  python tools/data_dictionary.py --index <folder> --out <file.csv>   [--system wired]
                                                    one row per recording found in the data folder (what it holds,
                                                    length, lost frames, EMG). The result names subjects' ids:
                                                    keep it out of git.

Field names use placeholders: <IMU> <UP> <LO> <JOINT> <TEST> <CAM> <KIND> <PAIR> (letters and digits), <SENSOR> and
<EVENT> (any text), <N> (digits). Standard library only.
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
COLS = ["system", "file", "field", "type", "unit", "description", "rate_or_time_base", "source", "source_lines", "basis"]
BEGIN, END = "<!-- BEGIN GENERATED TABLES (tools/data_dictionary.py --update) -->", "<!-- END GENERATED TABLES -->"
XLSX_PATH = os.path.join(ROOT, "docs", "data_dictionary.xlsx")
ALL_OF = {"(all imu.csv columns)": "imu.csv", "(all source columns)": "imu.csv"}
SYSTEMS = [("wireless", "IMU Wireless", "imu_wireless/data/"), ("wired", "IMU DAQ, wired", "data/")]
KIND = re.compile(r"(kind|type) = ")       # events.csv rows that describe values of the kind / type column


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
            bad.append(f"{r['system']} {r['file']} / {r['field']}: no source")
        for path, text in sources(r):
            n = find_line(path, text)
            if n is None:
                bad.append(f"{r['system']} {r['file']} / {r['field']}: not found in {path}: {text!r}")
            else:
                r["_src"].append((path, n))
        r["_lines"] = "; ".join(f"{p}:{n}" for p, n in r["_src"])
    return bad


# ---------------- docs/data_dictionary.md tables ----------------
def _cell(s):
    return s.replace("|", "\\|").replace("<", "&lt;").replace(">", "&gt;")


def tables(rows):
    out = []
    for k, (sysn, title, root) in enumerate(SYSTEMS, 1):
        out += ["", f"### 6.{k} {title} (`{root}`)"]
        out += _tables([r for r in rows if r["system"] == sysn])
    return "\n".join(out) + "\n"


def _tables(rows):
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
    return out


def md_with(rows):
    with open(MD_PATH, encoding="utf-8") as f:
        text = f.read()
    a, b = text.index(BEGIN) + len(BEGIN), text.index(END)
    return text[:a] + "\n" + tables(rows) + "\n" + text[b:]


# ---------------- compare with recordings ----------------
PLACE = {"<SENSOR>": r".+?", "<EVENT>": r".+?", "<N>": r"\d+"}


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
        elif not KIND.match(r["field"]):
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


WIRED_FILES = {"imu_samples_live.csv": "imu_samples.csv", "video.json": "video/video.json"}
WIRED_FILES.update({n: "session_info.json, participant.json, jig_alignment.json"
                    for n in ("session_info.json", "participant.json", "jig_alignment.json")})
WIRED_FILES.update({n: "data/calibration_last.json, data/spine_cal_last.json, data/expinfo_last.json"
                    for n in ("calibration_last.json", "spine_cal_last.json", "expinfo_last.json")})


def dict_file(path, emg_names, system="wireless"):
    """Dictionary file name for a file found on disk, or None when the dictionary does not cover it."""
    base, parent = os.path.basename(path), os.path.basename(os.path.dirname(path))
    if system == "wired":
        if base.lower().endswith(".mp4"):
            return "video/<trial>_<CAM>.mp4"
        return WIRED_FILES.get(base, base)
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


def kinds_of(rows):
    """[(regex, row)] of the events.csv kind / type values the dictionary names."""
    return [(pattern(v), r) for r in rows if r["file"] == "events.csv" and KIND.match(r["field"])
            for v in KIND.sub("", r["field"], 1).split(",")]


def check_data(rows, folder, system="wireless"):
    rows = [r for r in rows if r["system"] == system]
    known = {r["file"] for r in rows}
    seen, unknown, files, skipped = set(), {}, {}, {}
    kinds, kcol = kinds_of(rows), "type" if system == "wired" else "kind"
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
            fn = dict_file(p, emg, system)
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
                    ki = head.index(kcol) if fn == "events.csv" and kcol in head else None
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
                    hit = next((r for rx, r in kinds if rx.match(v)), None)
                    if hit is not None:
                        seen.add((hit["file"], hit["field"]))
                    else:
                        unknown.setdefault(f"events.csv: {kcol} {v}", p)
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


# ---------------- docs/data_dictionary.xlsx ----------------
def write_xlsx(rows, path=XLSX_PATH):
    """The csv as a workbook: one sheet per system (frozen header, filter, wrapped text) and a sheet of the files."""
    from openpyxl import Workbook
    from openpyxl.styles import Alignment, Font, PatternFill
    head = ["File", "Field", "Type", "Unit", "Meaning", "Rate / time base", "Written by (file:line)", "Basis"]
    widths = [24, 34, 18, 16, 90, 34, 44, 11]
    wb = Workbook()
    wb.remove(wb.active)

    def sheet(title, header, body, wd):
        ws = wb.create_sheet(title)
        ws.append(header)
        for c in ws[1]:
            c.font, c.fill = Font(bold=True, color="FFFFFF"), PatternFill("solid", start_color="333333")
        for line in body:
            ws.append(line)
        for row in ws.iter_rows(min_row=1):
            for c in row:
                c.alignment = Alignment(wrap_text=True, vertical="top")
        for k, w in enumerate(wd):
            ws.column_dimensions[chr(65 + k)].width = w
        ws.freeze_panes = "C2"
        ws.auto_filter.ref = ws.dimensions

    for sysn, title, _root in SYSTEMS:
        sheet(title.replace(",", ""), head,
              [[r["file"], r["field"].replace(", ", "\n"), r["type"], r["unit"], r["description"], r["rate_or_time_base"],
                r["_lines"].replace("; ", "\n"), r["basis"]] for r in rows if r["system"] == sysn], widths)
    files = []
    for r in rows:
        key = (r["system"], r["file"])
        if key not in [f[:2] for f in files]:
            files.append((r["system"], r["file"], sum(1 for x in rows if (x["system"], x["file"]) == key)))
    sheet("Files", ["System", "File", "Dictionary rows"], [list(f) for f in files], [12, 60, 16])
    sheet("Read me", ["Data dictionary of the recordings"], [
        ["Generated from docs/data_dictionary.csv by imu_wireless/tools/data_dictionary.py --xlsx. Edit the csv, not this file."],
        ["Explanations (folder layout, clocks, checks on real data, what is not established): docs/data_dictionary.md."],
        ["Basis: code = read from the code that writes the value; code+data = also seen in real recordings; data = measured."],
        ["Field names: <IMU> = an IMU name (T1 ... S2), <SENSOR> = an EMG sensor name; several fields of one row are on separate lines."]], [150])
    wb.save(path)


# ---------------- one row per recording ----------------
def _json(path):
    try:
        with open(path, encoding="utf-8") as f:
            d = json.load(f)
        return d if isinstance(d, dict) else {}
    except (OSError, ValueError):
        return {}


INDEX_COLS = ["system", "folder", "date", "subject", "task", "trial", "firmware", "frame_us", "duration_s", "frames",
              "missing_frames", "missing_pct", "imus", "imu_filled", "sync_ok", "emg_rate_hz", "emg_samples",
              "emg_channels", "videos", "files"]


def index_rows(folder, system="wireless"):
    """One dict per recording folder (a folder with session.json, or an MVC / RVC repetition with mvc.json)."""
    out = []
    for d, sub, names in os.walk(folder):
        sub.sort()
        if "session.json" not in names and "mvc.json" not in names:
            continue
        se, su = _json(os.path.join(d, "session.json")), _json(os.path.join(d, "summary.json"))
        mv, em = _json(os.path.join(d, "mvc.json")), _json(os.path.join(d, "emg.json"))
        vdir = os.path.join(d, "video")
        vids = [n for n in (os.listdir(vdir) if os.path.isdir(vdir) else []) if n.lower().endswith(".mp4")]
        row = {"system": system, "folder": os.path.relpath(d, folder).replace(os.sep, "/"),
               "date": se.get("date") or mv.get("date"), "subject": se.get("subject_id") or se.get("subject") or mv.get("subject"),
               "task": se.get("task") or mv.get("test"), "trial": se.get("trial") or mv.get("rep"),
               "duration_s": su.get("duration_s"), "videos": len(vids), "files": ";".join(sorted(names))}
        if system == "wired":
            fw, dq, sy = se.get("firmware") or {}, _json(os.path.join(d, "daq_meta.json")), su.get("daq_sync") or {}
            n, miss = su.get("frames_received"), su.get("missing_frames")
            row.update(firmware=" ".join(str(fw.get(k)) for k in ("fw", "ver") if fw.get(k)), frame_us=su.get("frame_us"),
                       frames=n, missing_frames=miss,
                       missing_pct=round(100.0 * miss / (n + miss), 3) if n and miss is not None else None,
                       imus=";".join(sorted(su.get("pods") or {})), sync_ok=sy.get("ok"),
                       emg_rate_hz=dq.get("rate_hz"), emg_samples=dq.get("n_samples"),
                       emg_channels=";".join(f"{c.get('name')}={c.get('side')} {c.get('muscle')}".strip()
                                             for c in dq.get("channel_labels") or [] if c.get("name") != "SYNC"))
        else:
            bd = se.get("board") or {}
            nm = em.get("names") or {}
            row.update(firmware=" ".join(str(bd.get(k)) for k in ("fw", "ver") if bd.get(k)), frame_us=se.get("frame_us"), frames=su.get("frames"),
                       missing_frames=su.get("missing"), missing_pct=su.get("missing_pct"),
                       imus=";".join(se.get("imus") or su.get("imus") or []), imu_filled="imu_filled.csv" in names,
                       emg_rate_hz=(em.get("rates") or {}).get("emg_hz"), emg_samples=(em.get("samples") or {}).get("emg"),
                       emg_channels=";".join(str(nm[k]) for k in nm) if isinstance(nm, dict) else "")
        out.append(row)
    return out


def write_index(folder, system, path):
    rows = index_rows(folder, system)
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, INDEX_COLS, lineterminator="\n")
        w.writeheader()
        w.writerows(rows)
    return len(rows)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--update", action="store_true")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--data")
    ap.add_argument("--system", choices=[s[0] for s in SYSTEMS], default="wireless")
    ap.add_argument("--xlsx", action="store_true")
    ap.add_argument("--index")
    ap.add_argument("--out")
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
    if a.xlsx:
        write_xlsx(rows)
        print("wrote", os.path.relpath(XLSX_PATH, ROOT))
    if a.index:
        if not a.out:
            ap.error("--index needs --out <file.csv>")
        print(f"{write_index(a.index, a.system, a.out)} recordings -> {a.out}")
    stale = [r for r in rows if r["source_lines"] != r["_lines"]]
    if a.check:
        with open(MD_PATH, encoding="utf-8") as f:
            md_ok = f.read() == md_with(rows)
        for r in stale:
            print(f"LINE MOVED: {r['system']} {r['file']} / {r['field']}: {r['source_lines']} -> {r['_lines']}")
        if not md_ok:
            print("docs/data_dictionary.md tables are not up to date")
        if stale or not md_ok:
            print("run: python tools/data_dictionary.py --update")
        print(f"{len(rows)} rows, {sum(len(r['_src']) for r in rows)} citations, {len(bad)} not found, {len(stale)} moved")
    if a.data:
        res = check_data(rows, a.data, a.system)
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
