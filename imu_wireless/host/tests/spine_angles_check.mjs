// Synthetic validation of the Review page's spine angles (static/spinemath.js). Run: node tests/spine_angles_check.mjs
// Builds jig-aligned sensor quaternions from known body-frame rotations, scrambles them with per-IMU heading / tilt
// offsets (what the jig alignment removes), and checks the angles come back. Prints one line per check, exits 1 on a fail.
import { qmul, qconj, spineAngles, alignQ, sensorAxes, axisMeaning } from "../static/spinemath.js";

const R = (ax, deg) => { const h = (deg * Math.PI) / 360, s = Math.sin(h); return [Math.cos(h), ax === "x" ? s : 0, ax === "y" ? s : 0, ax === "z" ? s : 0]; };
const chain = (...qs) => qs.reduce((a, b) => qmul(a, b), [1, 0, 0, 0]);
let seed = 7; const rnd = () => ((seed = (seed * 16807) % 2147483647) / 2147483647);
const randQ = () => chain(R("z", 360 * rnd()), R("y", 180 * rnd() - 90), R("x", 360 * rnd()));

const SPEC = { joints: [{ key: "ut", up: "T1", lo: "T7" }, { key: "lt", up: "T7", lo: "T12" }, { key: "ul", up: "T12", lo: "L3" }, { key: "ll", up: "L3", lo: "L5" }],
  kyphosis: { up: "T1", lo: "T12" }, lordosis: { up: "T12", lo: "S2" } };
const ORDER = ["S2", "L5", "L3", "T12", "T7", "T1"];
const JOINT_BELOW = { L5: null, L3: "ll", T12: "ul", T7: "lt", T1: "ut" };       // joint between a sensor and the one under it
const INCL = { S2: 20, L5: 5, L3: -10, T12: -25, T7: 0, T1: 20 };             // still-hold sagittal tilt of each sensor surface
// expected: kyphosis = T1 - T12 = 45; lordosis = -(T12 - S2) = 45

const B = R("z", 37), mount = randQ();                                         // body heading; one mounting for all pods
const off = Object.fromEntries(ORDER.map((n) => [n, n === "T1" ? [1, 0, 0, 0] : randQ()]));   // jig offsets (q = off * q_aligned)

// aligned quaternion of sensor n: B * G * C_n * incl_n * mount, C_n = joint rotations of every joint below n (lower first)
function pose(G, E) {
  const qa = {}; let C = [1, 0, 0, 0];
  for (const n of ORDER) {
    const j = JOINT_BELOW[n]; if (j && E[j]) C = qmul(C, E[j]);
    qa[n] = chain(B, G, C, R("x", INCL[n]), mount);
  }
  return qa;
}
const raw = (qa) => Object.fromEntries(Object.entries(qa).map(([n, q]) => [n, qmul(off[n], q)]));
const realign = (qr, al) => Object.fromEntries(Object.entries(qr).map(([n, q]) => [n, alignQ(al, n, q)]));
const q0 = pose([1, 0, 0, 0], {});
const cal = { q0, B, align: off };
const run = (G, E, c = cal) => spineAngles(SPEC, realign(raw(pose(G, E)), c.align), c, null);

let fails = 0;
function check(name, got, want, tol = 1e-6) {
  const bad = [];
  for (const [k, w] of Object.entries(want)) { const g = got[k]; if (!(Math.abs(g - w) <= tol)) bad.push(`${k}=${g?.toFixed?.(4)} (want ${w})`); }
  console.log(`${bad.length ? "FAIL" : "PASS"}  ${name}${bad.length ? "  " + bad.join(", ") : ""}`);
  if (bad.length) fails++;
}
const flat = (r) => {
  const o = { kyphosis: r.kyphosis, lordosis: r.lordosis };
  for (const [k, v] of Object.entries(r.joints)) { o[k + "_flex"] = v[0]; o[k + "_lat"] = v[1]; o[k + "_axial"] = v[2]; }
  return o;
};
const zeros = { ut_flex: 0, ut_lat: 0, ut_axial: 0, lt_flex: 0, lt_lat: 0, lt_axial: 0, ul_flex: 0, ul_lat: 0, ul_axial: 0, ll_flex: 0, ll_lat: 0, ll_axial: 0 };

// V1 still hold: joints 0, curvatures = the built-in standing curvature
check("V1 still hold: joints 0, kyphosis 45, lordosis 45", flat(run([1, 0, 0, 0], {})), { ...zeros, kyphosis: 45, lordosis: 45 });
// V2 one known rotation per joint, each read back on its own axis, others 0
const cases = [["ut", "x", 10, "flex"], ["lt", "x", -15, "flex"], ["ul", "y", 8, "lat"], ["ll", "z", 12, "axial"], ["ut", "z", -20, "axial"], ["lt", "y", -6, "lat"]];
for (const [j, ax, d, comp] of cases) {
  const r = flat(run([1, 0, 0, 0], { [j]: R(ax, d) }));
  const want = { ...zeros, [`${j}_${comp}`]: d };   // joint cells must be exact
  if (ax === "x") { if (j === "ut" || j === "lt") want.kyphosis = 45 + d; else want.lordosis = 45 - d; }
  check(`V2 ${j} ${comp} ${d}° -> that cell only${ax === "x" ? ", curvature changes by it" : ""}`, r, want);
  if (ax !== "x") {   // out-of-plane joint rotation inside a curved chain: the sagittal curvature moves a little (2nd order)
    const k = j === "ut" || j === "lt" ? "kyphosis" : "lordosis";
    check(`V2c ${j} ${comp} ${d}°: ${k} stays within 2° of 45 (cross-plane coupling ${(r[k] - 45).toFixed(2)}°)`, { [k]: r[k] }, { [k]: 45 }, 2);
  }
}
// V2b all four joints flexed together: kyphosis = 45 + ut + lt; lordosis = 45 - ul - ll (L5-S2 does not move)
check("V2b all joints flexed (5, 10, 15, 20)", flat(run([1, 0, 0, 0], { ut: R("x", 5), lt: R("x", 10), ul: R("x", 15), ll: R("x", 20) })),
  { ut_flex: 5, lt_flex: 10, ul_flex: 15, ll_flex: 20, kyphosis: 60, lordosis: 10 });
// V3 whole-body motion (lean, side bend, turn) changes nothing
for (const [nm, G] of [["forward lean 60°", R("x", 60)], ["side bend 25°", R("y", 25)], ["turn 120°", R("z", 120)], ["random", randQ()]])
  check(`V3 whole body ${nm}: all angles unchanged`, flat(run(G, {})), { ...zeros, kyphosis: 45, lordosis: 45 });
// V4 jig offsets: without applying them (the old Review behaviour) the angles are wrong; applied they are exact
const noAlign = spineAngles(SPEC, raw(pose([1, 0, 0, 0], {})), cal, null);
const err = Math.max(...Object.values(flat(noAlign)).map((v, k) => Math.abs(v - Object.values({ ...zeros, kyphosis: 45, lordosis: 45 })[k])));
console.log(`${err > 1 ? "PASS" : "FAIL"}  V4 jig offsets left out -> wrong by up to ${err.toFixed(1)}° (shows the alignment step matters)`); if (err <= 1) fails++;
// V5 no jig alignment in the calibration: curvatures become changes from the still hold (Δ)
const calNA = { q0: pose([1, 0, 0, 0], {}), B, align: null };
const rNA = spineAngles(SPEC, pose(R("x", 30), { ut: R("x", 7), ul: R("x", 4) }), calNA, null);
check("V5 no jig alignment: Δ kyphosis 7, Δ lordosis -4, absolute=false", { kyphosis: rNA.kyphosis, lordosis: rNA.lordosis, absolute: +rNA.absolute }, { kyphosis: 7, lordosis: -4, absolute: 0 });

// V6-V8 global axis letters = the sensors' own axes in the still hold, snapped to anatomical directions (sensorAxes)
const names = (f) => (f ? f.axes.map(axisMeaning).join(" ") : "none");
const same = (name, got, want) => { const ok = got === want; console.log(`${ok ? "PASS" : "FAIL"}  ${name}: ${got}`); if (!ok) fails++; };
// sensor X left, Y up, Z anterior on the body: columns of the sensor-to-body rotation = (1,0,0), (0,0,1), (0,-1,0) = Rx(+90)
const q0LUA = Object.fromEntries(ORDER.map((n) => [n, chain(B, R("x", INCL[n]), R("x", 90))]));
same("V6 pods mounted X left / Y up / Z anterior, tilted -25..20 deg", names(sensorAxes(q0LUA, B)), "left up anterior");
// recorded calibration data/261204/S887 (2026-12-06, pods in the jig): X right, Y up, Z posterior, each within 8 deg
const fS = sensorAxes({ T1: [0.4879743, 0.4772893, 0.5338394, 0.4990906], S2: [0.4879106, 0.4773979, 0.5337941, 0.4990976] }, [0.7698993, 0, 0, -0.6381654]);
same("V7 recorded calibration S887", names(fS), "right up posterior");
same("V7 its axes are within 8 deg of the snapped ones", String(fS && Math.max(...fS.off_deg) < 8), "true");
same("V8 no forward-bend axis -> no frame", names(sensorAxes(q0LUA, null)), "none");
same("V8 pods 45 deg between two anatomical axes -> no frame", names(sensorAxes({ a: chain(B, R("z", 45)) }, B)), "none");

console.log(fails ? `${fails} check(s) failed` : "all checks passed");
process.exit(fails ? 1 : 0);
