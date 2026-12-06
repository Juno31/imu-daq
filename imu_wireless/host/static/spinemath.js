// Quaternion helpers and the Review page's spine angles. No dependencies (no three.js), so tests can import it in Node.
// Quaternions are [w, x, y, z]. Body frame: X left, Y posterior, Z up; flexion = +X (forward), lateral bend = +Y (left),
// axial rotation = +Z (left), as eulerXYZ reports them.
export const qmul = (a, b) => [
  a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
  a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
  a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
  a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
];
export const qconj = (q) => [q[0], -q[1], -q[2], -q[3]];
export const qnorm = (q) => { const n = Math.hypot(...q) || 1; return q.map((v) => v / n); };
const qpos = (q) => (q[0] < 0 ? q.map((v) => -v) : q);
export function qpow(q, f) {
  q = qpos(q);
  const s = Math.hypot(q[1], q[2], q[3]);
  if (s < 1e-9) return [1, 0, 0, 0];
  const th = 2 * Math.atan2(s, q[0]) * f, k = Math.sin(th / 2) / s;
  return [Math.cos(th / 2), q[1] * k, q[2] * k, q[3] * k];
}
export function eulerXYZ(q) {                // intrinsic X-Y-Z -> [flexion, lateral, axial] deg
  const D = 180 / Math.PI, [w, x, y, z] = q;
  const r00 = 1 - 2 * (y * y + z * z), r01 = 2 * (x * y - w * z), r02 = 2 * (x * z + w * y);
  const r12 = 2 * (y * z - w * x), r22 = 1 - 2 * (x * x + y * y);
  return [Math.atan2(-r12, r22) * D, Math.asin(Math.max(-1, Math.min(1, r02))) * D, Math.atan2(-r01, r00) * D];
}
// segment rotation from standing in the body frame: B^-1 (q q0^-1) B
export function segment(q, q0, B) {
  if (!q || !q0 || !isFinite(q[0])) return null;
  const g = qmul(q, qconj(q0)), b = B || [1, 0, 0, 0];
  return qnorm(qmul(qmul(qconj(b), g), b));
}
// Jig alignment (calibration step 3a): q_aligned = conj(offset) * q puts every IMU in the reference IMU's world frame.
// spine_cal.json's q0 was taken with these offsets, so recorded quaternions need them too before they meet q0.
export const alignQ = (al, n, q) => (al && al[n] && q && isFinite(q[0]) ? qmul(qconj(al[n]), q) : q);

// Joint angle of `up` relative to `lo` (both body-frame rotations from standing, from segment()): [flex, lat, axial] deg,
// 0 in the still hold. Same convention as the former single T7-relative-to-T12 readout.
export function jointAngles(segUp, segLo) {
  return segUp && segLo ? eulerXYZ(qmul(qconj(segLo), segUp)) : null;
}

// Sagittal curvature between two skin sensors, in degrees, including the curvature already present in the still hold:
// the flexion component of the upper sensor's orientation relative to the lower one, expressed in the lower segment's
// body axes. qUp / qLo: jig-aligned quaternions now; q0Lo: the lower sensor's aligned still-hold quaternion; B: the
// body frame from the forward bend. The jig alignment makes all sensor frames parallel in the jig, so this is the
// angle between the two sensors' surfaces (the dual-inclinometer / IMU pitch-difference method), assuming every pod sits
// on the back the same way round. Positive = upper sensor tilted forward (kyphotic).
export function curvature(qUp, qLo, q0Lo, B) {
  if (!qUp || !qLo || !q0Lo || !isFinite(qUp[0]) || !isFinite(qLo[0])) return NaN;
  const M = qmul(qconj(q0Lo), B || [1, 0, 0, 0]);                 // body axes of the lower segment, in its sensor frame
  return eulerXYZ(qmul(qmul(qconj(M), qmul(qconj(qLo), qUp)), M))[0];
}

// Everything the Spine model card shows for one frame.
//   spec  {joints: [{key, label, up, lo}], kyphosis: {up, lo} | null, lordosis: {up, lo} | null} (braces.js ANGLES)
//   qa    {segment name: jig-aligned quaternion now}; cal {q0, B, align}; map {segment: pod}
// Returns {joints: {key: [flex, lat, axial] | null}, kyphosis, lordosis, absolute}: absolute = the curvatures include the
// still-hold curvature (needs the jig alignment); otherwise they are changes from the still hold (Δ).
export function spineAngles(spec, qa, cal, map) {
  const B = cal.B || [1, 0, 0, 0], q0 = cal.q0 || {};
  const pod = (s) => (map && map[s]) || s;
  const seg = (s) => segment(qa[pod(s)], q0[pod(s)], B);
  const joints = {};
  for (const j of spec.joints || []) joints[j.key] = jointAngles(seg(j.up), seg(j.lo));
  const absolute = !!(cal.align && cal.B);
  const curve = (c, sign) => {
    if (!c) return NaN;
    if (absolute) return sign * curvature(qa[pod(c.up)], qa[pod(c.lo)], q0[pod(c.lo)], B);
    const a = jointAngles(seg(c.up), seg(c.lo));
    return a ? sign * a[0] : NaN;
  };
  return { joints, kyphosis: curve(spec.kyphosis, 1), lordosis: curve(spec.lordosis, -1), absolute };
}

// Global axis letters = the sensors' own X / Y / Z axes in the still hold, each snapped to the nearest anatomical
// direction of the body frame (X left, Y posterior, Z up), so the displayed frame stays gravity-vertical and is one
// frame for every sensor. q0: {name: still-hold quaternion}, B: body frame. Returns {axes: [dirX, dirY, dirZ] (signed
// unit vectors in the body frame), off_deg: [angle between each mean sensor axis and its snapped direction]}, or
// null when there is no calibration or the sensor axes are not within 40 deg of three different anatomical axes.
export const DEFAULT_AXES = [[1, 0, 0], [0, 0, 1], [0, -1, 0]];      // before calibration: X left, Y up, Z anterior
export function sensorAxes(q0, B) {
  if (!q0 || !B) return null;
  const sum = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
  let n = 0;
  for (const q of Object.values(q0)) {
    if (!q || !isFinite(q[0])) continue;
    const [w, x, y, z] = qnorm(qmul(qconj(B), q));                 // sensor frame -> body frame
    const cols = [[1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)],
      [2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x)],
      [2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)]];
    cols.forEach((c, i) => c.forEach((v, k) => { sum[i][k] += v; }));
    n++;
  }
  if (!n) return null;
  const axes = [], off = [], used = new Set();
  for (const c of sum) {
    const len = Math.hypot(...c); if (len < 1e-9) return null;
    const u = c.map((v) => v / len), k = [0, 1, 2].reduce((a, b) => (Math.abs(u[b]) > Math.abs(u[a]) ? b : a));
    if (used.has(k) || Math.abs(u[k]) < Math.cos((40 * Math.PI) / 180)) return null;
    used.add(k);
    axes.push([0, 1, 2].map((j) => (j === k ? Math.sign(u[k]) : 0)));
    off.push((Math.acos(Math.min(1, Math.abs(u[k]))) * 180) / Math.PI);
  }
  return { axes, off_deg: off };
}
// anatomical name of a signed body-frame axis direction
export const axisMeaning = (d) => (d[0] ? (d[0] > 0 ? "left" : "right") : d[1] ? (d[1] > 0 ? "posterior" : "anterior") : d[2] > 0 ? "up" : "down");
