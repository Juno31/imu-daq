// IMU layouts of the spine braces. No dependencies: imported by spinemodel.js and spine.js, and loaded with import() by app.js.
// IMU placements. The board's pod names pick one (useBrace): the senior's SID Lab brace (8 sensors) or the
// second set (6 sensors). up / lo = the two sensors whose relative angle is the headline readout.
// S1 / S2 sit on the sacrum, so they drive the pelvis segment; the model has no C7, so C7 drives T1.
export const BRACES = [
  { key: "brace8", label: "SID Lab brace · 8 IMUs", sensors: ["C7", "T3", "T6", "T9", "T11", "L1", "L3", "S1"], up: "T6", lo: "T11",
    angles: { joints: [{ key: "j", label: "T6–T11", up: "T6", lo: "T11" }], kyphosis: null, lordosis: null } },
  { key: "set6", label: "Second set · 6 IMUs", sensors: ["T1", "T7", "T12", "L3", "L5", "S2"], up: "T7", lo: "T12",
    // Review's key angles: each region's upper sensor relative to its lower one; kyphosis T1–T12, lordosis T12–S2
    angles: { joints: [
      { key: "ut", label: "Upper thorax", up: "T1", lo: "T7" }, { key: "lt", label: "Lower thorax", up: "T7", lo: "T12" },
      { key: "ul", label: "Upper lumbar", up: "T12", lo: "L3" }, { key: "ll", label: "Lower lumbar", up: "L3", lo: "L5" }],
      kyphosis: { up: "T1", lo: "T12" }, lordosis: { up: "T12", lo: "S2" } } },
];
export const NODE_OF = { S1: "pelvis", S2: "pelvis", C7: "T1" };
export const nodeOf = (s) => NODE_OF[s] || s;
// the layout that shares the most names with the board's pods; none shared: the last one used
export function braceFor(names) {
  let best = null, n = 0;
  for (const b of BRACES) { const k = b.sensors.filter((s) => (names || []).includes(s)).length; if (k > n) { best = b; n = k; } }
  if (best) return best;
  let last = null; try { last = localStorage.getItem("brace"); } catch { /* no storage */ }
  return BRACES.find((b) => b.key === last) || BRACES[0];
}
export let BRACE = braceFor([]);
export let SENSOR_SEGS = BRACE.sensors, UP = BRACE.up, LO = BRACE.lo, ANGLES = BRACE.angles;
export let SENSOR_NODES = new Set(SENSOR_SEGS.map(nodeOf));
// switch to the layout of these pod names; true if it changed (pages built for the old one should reload)
export function useBrace(names) {
  const b = braceFor(names);
  try { localStorage.setItem("brace", b.key); } catch { /* no storage */ }
  if (b === BRACE) return false;
  BRACE = b; SENSOR_SEGS = b.sensors; UP = b.up; LO = b.lo; ANGLES = b.angles; SENSOR_NODES = new Set(SENSOR_SEGS.map(nodeOf));
  labelBrace();
  return true;
}
// fill the page's data-seg="up" / "lo" / "label" elements with the current layout's names
export function labelBrace(root = document) {
  for (const e of root.querySelectorAll("[data-seg]")) e.textContent = e.dataset.seg === "up" ? UP : e.dataset.seg === "lo" ? LO : BRACE.label;
}
if (typeof document !== "undefined") labelBrace();
