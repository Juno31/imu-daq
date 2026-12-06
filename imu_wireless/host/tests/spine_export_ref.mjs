// Reference for tests/test_spine_export.py: the Review page's own maths (static/spinemath.js, static/braces.js) run on a
// trial folder, the way static/review.js does it (openRec: jig alignment per frame; calState: segment map; anglesAt).
// Usage: node spine_export_ref.mjs <trial folder> '<align_after JSON or null>'   -> JSON on stdout
import fs from "node:fs";
import path from "node:path";
import { alignQ, spineAngles, qmul, qconj } from "../static/spinemath.js";
import { BRACES, braceFor } from "../static/braces.js";

const [folder, aaJson] = process.argv.slice(2);
const filled = path.join(folder, "imu_filled.csv");
const lines = fs.readFileSync(fs.existsSync(filled) ? filled : path.join(folder, "imu.csv"), "utf8").split(/\r?\n/).filter((l) => l);
const head = lines[0].split(","), col = Object.fromEntries(head.map((h, i) => [h, i]));
const rows = lines.slice(1).map((l) => l.split(","));
const names = head.filter((h) => h.endsWith("_ok")).map((h) => h.slice(0, -3));
const cal = JSON.parse(fs.readFileSync(path.join(folder, "spine_cal.json"), "utf8"));
const alignAfter = JSON.parse(aaJson || "null") || {};
const num = (v) => (v === "" || v === undefined || v === "nan" ? NaN : parseFloat(v));
const t0 = num(rows[0][col.t_us]);
const t = rows.map((r) => (num(r[col.t_us]) - t0) / 1e6);
// quaternions as recorded; a frame where the IMU was not running counts as missing (the export leaves it empty)
const pods = {};
for (const n of names) pods[n] = rows.map((r) => (num(r[col[n + "_ok"]]) > 0 ? ["w", "x", "y", "z"].map((c) => num(r[col[`${n}_${c}`]])) : [NaN, NaN, NaN, NaN]));
// review.js openRec
if (cal.align) for (const n of names) {
  const aa = alignAfter[n];
  pods[n] = pods[n].map((q, i) => (aa && t[i] >= aa.t ? alignQ({ [n]: aa.align }, n, q) : alignQ(cal.align, n, q)));
}
// review.js calState
const brace = braceFor(names), UP = brace.up, LO = brace.lo, c = cal;
const map = c && c.map && names.includes(c.map[UP]) && names.includes(c.map[LO]) ? { ...c.map }
  : names.includes(UP) && names.includes(LO) ? { [UP]: UP, [LO]: LO } : { [UP]: names[0], [LO]: names[1] };
for (const s of brace.sensors) if (!map[s] && names.includes(s)) map[s] = s;
const pod = (s) => map[s] || s;
const present = brace.sensors.filter((s) => names.includes(pod(s)));
const fin = (v) => (v != null && isFinite(v) ? v : null);
const frames = [];
for (let i = 0; i < t.length; i++) {
  const qa = Object.fromEntries(names.map((n) => [n, pods[n][i]]));
  const r = spineAngles(brace.angles, qa, { q0: cal.q0, B: cal.B, align: cal.align }, map);   // review.js anglesAt
  const rel = {};
  for (let k = 0; k + 1 < present.length; k++) {
    const up = present[k], lo = present[k + 1];
    rel[`${up}_${lo}`] = qmul(qconj(qa[pod(lo)]), qa[pod(up)]).map(fin);
  }
  frames.push({ joints: Object.fromEntries(Object.entries(r.joints).map(([k, v]) => [k, v ? v.map(fin) : null])),
    kyphosis: fin(r.kyphosis), lordosis: fin(r.lordosis), absolute: r.absolute, rel });
}
process.stdout.write(JSON.stringify({ braces: BRACES.map(({ key, sensors, up, lo, angles }) => ({ key, sensors, up, lo, angles })),
  layout: brace.key, map, t, frames }));
