// 3D spine model for the Review page: same OpenSim Gait2392 meshes and pose rules as the Spine view
// (spine.js). Pose input: each sensor's orientation relative to standing, in the body frame
// (X left, Y posterior, Z up); see SENSOR_SEGS / jointsFromSensors.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { mergeVertices } from "three/addons/utils/BufferGeometryUtils.js";

import { qmul, qconj, qpow, sensorAxes, axisMeaning, DEFAULT_AXES } from "/static/spinemath.js";
export { qmul, qconj, qnorm, qpow, eulerXYZ, segment } from "/static/spinemath.js";

const ORDER = ["pelvis", "L5", "L4", "L3", "L2", "L1", "T12", "T11", "T10", "T9", "T8", "T7", "T6", "T5", "T4", "T3", "T2", "T1"];
const idx = Object.fromEntries(ORDER.map((n, i) => [n, i]));
const toOs = (q) => new THREE.Quaternion(-q[2], q[3], -q[1], q[0]);   // body frame -> OpenSim frame
const MODEL_HEIGHT_CM = 180;

// Global reference frame of the spine view. The model is posed with R_i = B^-1 (q_i q0_i^-1) B (spine.js header), so
// the frame it moves in is fixed at calibration: left = the forward-bend axis (horizontal), up = the game rotation
// vector's vertical (gravity), posterior = up x left. It stays where the participant stood during calibration: it
// does not follow the body when the participant turns.
// The letters shown are the sensors' own X / Y / Z in the still hold, snapped to those anatomical directions
// (spinemath.js sensorAxes), so "X" in the view is the direction a sensor's X axis pointed when calibrated. Before a
// calibration: DEFAULT_AXES (X left, Y up, Z anterior). Only the displayed letters change; the angle math does not.
export const GLOBAL_AXES = [{ name: "X", color: 0xe5484d }, { name: "Y", color: 0x30a46c }, { name: "Z", color: 0x3b82f6 }];
// a body-frame vector in the scene's (OpenSim) frame; the same mapping toOs applies to rotations
export const vecToOs = (v) => new THREE.Vector3(-v[1], v[2], -v[0]);
function axisLabel(name, meaning, color) {
  const c = document.createElement("canvas"), g = c.getContext("2d"), face = "ui-sans-serif, system-ui, sans-serif";
  const f1 = "700 44px " + face, f2 = "500 32px " + face;
  g.font = f1; const w1 = g.measureText(name).width;
  g.font = f2; const w2 = g.measureText(meaning).width;
  c.width = Math.ceil(w1 + w2) + 42; c.height = 64;
  g.textBaseline = "alphabetic";
  g.fillStyle = "rgba(17,20,24,.78)"; g.beginPath(); g.roundRect(0, 0, c.width, c.height, 14); g.fill();
  g.fillStyle = "#" + color.toString(16).padStart(6, "0");
  g.font = f1; g.fillText(name, 16, 47);
  g.font = f2; g.fillText(meaning, 26 + w1, 45);
  const tex = new THREE.CanvasTexture(c); tex.colorSpace = THREE.SRGBColorSpace;
  const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true }));
  const h = 0.42; sp.scale.set(h * c.width / c.height, h, 1); sp.renderOrder = 10;
  return sp;
}
// Labeled triad of the global frame, drawn as an inset in the view's bottom-left corner. It turns with the camera, so
// it always shows where the global axes point in the current view, and the model can never hide it. The arrows show
// directions only (no origin, no length scale). render() goes right after the main scene's render call.
export function makeAxes() {
  const HALF_H = 1.75, ASPECT = 1.4;                    // inset frustum: wider than tall, so the labels fit beside the arrows
  const scene = new THREE.Scene(), cam = new THREE.OrthographicCamera(-HALF_H * ASPECT, HALF_H * ASPECT, HALF_H, -HALF_H, 0.1, 20);
  const up = new THREE.Vector3(0, 1, 0), vp = new THREE.Vector4(), triad = new THREE.Group();
  scene.add(triad, new THREE.Mesh(new THREE.SphereGeometry(0.06, 12, 8), new THREE.MeshBasicMaterial({ color: 0x8a93a3 })));
  let sig = "", lastQ0, lastB;
  function build(dirs) {                               // dirs: body-frame direction of X, Y, Z
    if (sig === dirs.join()) return false;
    sig = dirs.join();
    for (const o of [...triad.children]) {
      triad.remove(o);
      o.traverse((c) => { if (c.geometry) c.geometry.dispose(); if (c.material) { if (c.material.map) c.material.map.dispose(); c.material.dispose(); } });
    }
    GLOBAL_AXES.forEach((a, i) => {
      const d = vecToOs(dirs[i]), m = new THREE.MeshBasicMaterial({ color: a.color }), arrow = new THREE.Group();
      const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.028, 0.028, 0.8, 12), m); shaft.position.y = 0.4;
      const head = new THREE.Mesh(new THREE.ConeGeometry(0.085, 0.24, 16), m); head.position.y = 0.9;
      arrow.add(shaft, head); arrow.quaternion.setFromUnitVectors(up, d);
      const label = axisLabel(a.name, axisMeaning(dirs[i]), a.color); label.position.copy(d).multiplyScalar(1.32);
      triad.add(arrow, label);
    });
    return true;
  }
  build(DEFAULT_AXES);
  const axes = {
    visible: true,
    // name the axes after the sensors' still-hold axes of this calibration; true when the triad changed
    setFrame(q0, B) {
      if (q0 === lastQ0 && B === lastB) return false;
      lastQ0 = q0; lastB = B;
      const f = sensorAxes(q0, B);
      return build(f ? f.axes : DEFAULT_AXES);
    },
    render(renderer, camera) {
      if (!axes.visible) return;
      cam.quaternion.copy(camera.quaternion); cam.position.set(0, 0, 8).applyQuaternion(cam.quaternion); cam.updateMatrixWorld();
      const auto = renderer.autoClear; renderer.getViewport(vp);
      renderer.autoClear = false; renderer.clearDepth(); const h = Math.round(Math.max(150, Math.min(210, renderer.domElement.clientWidth * 0.4)));   // CSS px
      renderer.setViewport(4, 4, Math.round(h * ASPECT), h);
      renderer.render(scene, cam);
      renderer.setViewport(vp); renderer.autoClear = auto;
    },
  };
  return axes;
}

// IMU layouts (which levels carry a sensor) live in braces.js, shared with the main page's classic scripts.
import { NODE_OF, SENSOR_SEGS, SENSOR_NODES } from "/static/braces.js";
export { BRACES, NODE_OF, BRACE, SENSOR_SEGS, UP, LO, ANGLES, SENSOR_NODES, braceFor, useBrace, labelBrace } from "/static/braces.js";
const nodeOf = (s) => NODE_OF[s] || s;
// segQ: {segment name: body-frame rotation from standing, or null}. Levels between two sensors share
// the relative rotation equally; levels above the top sensor follow it. Without a pelvis (S1 / S2) sensor,
// (1 - share) of the lowest sensor's rotation goes to the pelvis and the rest is spread up to it.
export function jointsFromSensors(segQ, share = 0.7) {
  const J = ORDER.map(() => [1, 0, 0, 0]);
  const a = SENSOR_SEGS.filter((s) => segQ && segQ[s]).map((s) => [idx[nodeOf(s)], segQ[s]]).sort((x, y) => x[0] - y[0]);
  if (!a.length) return J;
  const [i0, q0] = a[0];
  if (i0 === idx.pelvis) J[idx.pelvis] = q0;
  else {
    const pel = qpow(q0, 1 - share), step = qpow(qmul(qconj(pel), q0), 1 / (i0 - idx.pelvis));
    J[idx.pelvis] = pel;
    for (let k = idx.pelvis + 1; k <= i0; k++) J[k] = step;
  }
  for (let n = 1; n < a.length; n++) {
    const [i, qa] = a[n - 1], [j, qb] = a[n];
    if (j === i) continue;
    const step = qpow(qmul(qconj(qa), qb), 1 / (j - i));
    for (let k = i + 1; k <= j; k++) J[k] = step;
  }
  return J;
}

// Sensor path trails: one colour per sensor level of the current layout, in SENSOR_SEGS order (top to bottom).
// Eight colours cover the 8-IMU brace; the legend in the 3D view names them.
export const TRAIL_COLORS = [0x4e9af1, 0xea7a1a, 0x3ccf91, 0xe5c84b, 0xc77dff, 0xff6b8a, 0x5ad8e6, 0xb0b7c3];
export const trailColor = (k) => TRAIL_COLORS[k % TRAIL_COLORS.length];
// legend overlay in the 3D stage (top left); update(on) redraws it for the current layout
export function trailLegend(host) {
  const el = document.createElement("div");
  el.className = "trail-legend";
  el.style.cssText = "position:absolute;left:8px;top:8px;display:flex;flex-direction:column;gap:2px;font:600 11px ui-monospace,monospace;pointer-events:none;z-index:2";
  if (getComputedStyle(host).position === "static") host.style.position = "relative";
  host.appendChild(el);
  let sig = "";
  return (on) => {
    const now = on ? SENSOR_SEGS.join() : "";
    if (now === sig) return;
    sig = now;
    el.innerHTML = on ? SENSOR_SEGS.map((n, k) => `<span style="display:flex;align-items:center;gap:5px;color:#${trailColor(k).toString(16).padStart(6, "0")}">` +
      `<i style="width:14px;height:2px;background:currentColor;display:block"></i>${n}</span>`).join("") : "";
  };
}
// world position of every sensor box, per SENSOR_SEGS entry -> ring buffers drawn as lines
export function makeTrails(scene, boxOf, n) {
  const wp = new THREE.Vector3();
  let lines = [], sig = "", count = 0;
  function build() {
    for (const l of lines) { scene.remove(l.line); l.line.geometry.dispose(); l.line.material.dispose(); }
    lines = SENSOR_SEGS.map((sgm, k) => {
      const pos = new Float32Array(n * 3), geo = new THREE.BufferGeometry();
      geo.setAttribute("position", new THREE.BufferAttribute(pos, 3));
      const line = new THREE.Line(geo, new THREE.LineBasicMaterial({ color: trailColor(k) }));
      line.frustumCulled = false; line.visible = false; scene.add(line);
      return { sgm, pos, line };
    });
    sig = SENSOR_SEGS.join(); count = 0;
  }
  const read = (l) => { const b = boxOf(l.sgm); if (!b) return null; b.updateWorldMatrix(true, false); return wp.setFromMatrixPosition(b.matrixWorld); };
  return {
    clear() { count = 0; for (const l of lines) l.line.visible = false; },
    // live: append the current pose's sensor positions (the first sample fills the whole buffer)
    push() {
      if (sig !== SENSOR_SEGS.join()) build();
      for (const l of lines) {
        const w = read(l); if (!w) { l.line.visible = false; continue; }
        if (count === 0) for (let k = 0; k < n; k++) l.pos.set([w.x, w.y, w.z], k * 3);
        else { l.pos.copyWithin(0, 3); l.pos.set([w.x, w.y, w.z], (n - 1) * 3); }
        l.line.geometry.attributes.position.needsUpdate = true; l.line.visible = true;
      }
      count++;
    },
    // replay: the whole trail from a list of poses (oldest first); apply(k) poses the model for sample k
    fill(m, apply) {
      if (sig !== SENSOR_SEGS.join()) build();
      m = Math.min(m, n);
      for (let k = 0; k < m; k++) {
        apply(k);
        for (const l of lines) { const w = read(l); if (w) l.pos.set([w.x, w.y, w.z], k * 3); }
      }
      for (const l of lines) {
        l.line.geometry.setDrawRange(0, m); l.line.geometry.attributes.position.needsUpdate = true;
        l.line.visible = m > 1 && !!boxOf(l.sgm);
      }
      count = m;
    },
  };
}

export async function createSpine(host) {
  const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(2, window.devicePixelRatio));
  host.appendChild(renderer.domElement);
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(32, 1, 1, 2000);
  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  scene.add(new THREE.HemisphereLight(0xffffff, 0x6b7280, 1.4));
  const key = new THREE.DirectionalLight(0xffffff, 1.8); key.position.set(80, 120, 60); scene.add(key);
  const rim = new THREE.DirectionalLight(0xbfd4ff, 0.8); rim.position.set(-80, 40, -90); scene.add(rim);
  const grid = new THREE.GridHelper(120, 24, 0x8a93a3, 0x8a93a3);
  grid.material.opacity = 0.18; grid.material.transparent = true; grid.position.y = -12; scene.add(grid);

  const model = await (await fetch("/static/models/spine_opensim.json")).json();
  const mats = {
    bone: new THREE.MeshStandardMaterial({ color: 0xeee6d3, roughness: 0.55 }),
    sensorBone: new THREE.MeshStandardMaterial({ color: 0x9db4f0, roughness: 0.5 }),
    disc: new THREE.MeshStandardMaterial({ color: 0x6fb7cf, roughness: 0.35 }),
    ribs: new THREE.MeshStandardMaterial({ color: 0xeee6d3, roughness: 0.6, transparent: true, opacity: 0.7, depthWrite: false }),
    head: new THREE.MeshStandardMaterial({ color: 0xeee6d3, roughness: 0.6, transparent: true, opacity: 0.85 }),
  };
  const sensorMat = new THREE.MeshStandardMaterial({ color: 0xea7a1a, roughness: 0.4, emissive: 0x3a1a00 });
  const nodes = [], ribs = [], bones = [], piv = model.pivots, root = new THREE.Group();
  scene.add(root);
  let parent = root, prev = [0, 0, 0];
  for (const name of ORDER) {
    const p = piv[name], node = new THREE.Group();
    node.position.set(p[0] - prev[0], p[1] - prev[1], p[2] - prev[2]);
    parent.add(node);
    const holder = new THREE.Group(); holder.position.set(-p[0], -p[1], -p[2]); node.add(holder);
    nodes.push({ node, holder });
    parent = node; prev = p;
  }
  for (const m of model.meshes) {
    const i = idx[m.segment]; if (i === undefined) continue;
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(m.pos, 3));
    g.setIndex(m.idx);
    const geo = mergeVertices(g, 1e-3); geo.computeVertexNormals();
    const mesh = new THREE.Mesh(geo, mats[m.kind] || mats.bone);
    if (m.kind === "ribs") { ribs.push(mesh); mesh.renderOrder = 2; }
    nodes[i].holder.add(mesh);
    if (m.kind === "bone") {                 // every bone gets a sensor box; markSensors shows the used ones
      const a = geo.attributes.position; let best = 0;
      for (let k = 1; k < a.count; k++) if (a.getX(k) < a.getX(best)) best = k;
      const s = new THREE.Mesh(new THREE.BoxGeometry(0.5, 2.0, 2.6), sensorMat);
      s.position.set(a.getX(best) - 0.45, a.getY(best), a.getZ(best));
      nodes[i].holder.add(s);
      bones.push({ mesh, box: s, seg: m.segment });
    }
  }
  function markSensors() {                   // the current layout's sensor levels: blue bone + orange box
    for (const b of bones) { const on = SENSOR_NODES.has(b.seg); b.mesh.material = on ? mats.sensorBone : mats.bone; b.box.visible = on; }
    dirty = true;
  }

  let scale = 1, view = "side", dirty = true;
  markSensors();
  const TRAIL_N = 400;
  const trails = makeTrails(scene, (sgm) => { const b = bones.find((x) => x.seg === nodeOf(sgm)); return b && b.box; }, TRAIL_N);
  const legend = trailLegend(host);
  const axes = makeAxes();
  const setPose = (segQ, share) => { const J = jointsFromSensors(segQ, share); nodes.forEach((nd, i) => nd.node.quaternion.copy(toOs(J[i]))); };
  function resize() {
    const w = host.clientWidth, h = host.clientHeight;
    renderer.setSize(w, h, false); renderer.domElement.style.width = w + "px"; renderer.domElement.style.height = h + "px";
    camera.aspect = w / Math.max(1, h); camera.updateProjectionMatrix(); dirty = true;
  }
  function setView(v) {
    view = v;
    const T = [-6, 32, 0].map((c) => c * scale);
    const p = { side: [-6, 38, 190], front: [190, 38, 0], back: [-200, 38, 0], iso: [-140, 85, 135] }[v].map((c) => c * scale);
    camera.position.set(...p); controls.target.set(...T); controls.update(); dirty = true;
  }
  new ResizeObserver(resize).observe(host); resize(); setView(view);
  controls.addEventListener("change", () => { dirty = true; });
  // the browser's graphics process restarted: three.js rebuilds its state, the scene has to be drawn again
  renderer.domElement.addEventListener("webglcontextrestored", () => { dirty = true; });

  (function loop() {                         // render only when something changed
    controls.update();
    if (dirty) { renderer.render(scene, camera); axes.render(renderer, camera); dirty = false; }
    requestAnimationFrame(loop);
  })();

  return {
    setView, markSensors,
    setHeight(cm) { scale = cm >= 100 && cm <= 230 ? cm / MODEL_HEIGHT_CM : 1; root.scale.setScalar(scale); setView(view); },
    setRibs(on) { for (const r of ribs) r.visible = on; dirty = true; },
    setAxes(on) { axes.visible = !!on; dirty = true; },
    setAxesFrame(q0, B) { if (axes.setFrame(q0, B)) dirty = true; },
    // {segment: q}; null = neutral standing pose. history: earlier poses (oldest first) drawn as each sensor's
    // path trail, ending at this pose; null / empty = no trails
    pose(segQ, share = 0.7, history = null) {
      const h = segQ && history ? history.filter(Boolean).slice(-(TRAIL_N - 1)) : [];
      if (h.length) trails.fill(h.length + 1, (k) => setPose(k < h.length ? h[k] : segQ, share));
      else trails.clear();
      legend(h.length > 0);
      setPose(segQ, share);
      dirty = true;
    },
  };
}
