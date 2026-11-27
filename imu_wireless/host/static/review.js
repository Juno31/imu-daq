// Review page: a finished recording from /api/recording (recorder.load_recording): IMU quaternions on the board
// clock, events, and the spine calibration saved with it (spine_cal.json) for the angles and the 3D replay.
import { createSpine, segment, eulerXYZ, qmul, qconj, SENSOR_SEGS, UP, LO, useBrace } from "/static/spinemodel.js";

const $ = (id) => document.getElementById(id);
const DEG = 180 / Math.PI;
const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
const css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
let items = [], R = null, cur = 0, playing = false, spine = null, D = null;

function rpy(q) {
  const [w, x, y, z] = q;
  return [Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) * DEG,
    Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x)))) * DEG,
    Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) * DEG];
}

async function loadList() {
  const j = await (await fetch("/api/recordings", { cache: "no-store" })).json();
  items = j.items || [];
  drawList();
}
function drawList() {
  const f = $("rvFilter").value.trim().toLowerCase();
  const show = items.filter((r) => !f || r.rel.toLowerCase().includes(f));
  $("rvList").innerHTML = show.length ? show.map((r) => `<button class="rvitem${R && R.rel === r.rel ? " cur" : ""}" data-rel="${esc(r.rel)}">
      <b>${esc(r.name)}</b><span class="hint">${esc(r.date)} · ${r.duration_s != null ? r.duration_s.toFixed(1) + " s" : ""} · ${r.missing ? r.missing + " missing" + (r.filled ? (r.filled.still_missing ? ", partly filled" : ", filled from SD") : "") : "complete"}</span></button>`).join("")
    : `<div class="empty">No recordings.</div>`;
  for (const b of $("rvList").querySelectorAll("[data-rel]")) b.onclick = () => { location.hash = encodeURIComponent(b.dataset.rel); };
}
$("rvFilter").addEventListener("input", drawList);

// ---------------- derived signals ----------------
function derive(r) {
  const names = r.names, n = r.t.length, cal = r.cal || {};
  // sensor placement: the calibration's map (segment -> IMU), or IMUs named after their segment
  const map = {};
  for (const s of SENSOR_SEGS) map[s] = cal.map && names.includes(cal.map[s]) ? cal.map[s] : names.includes(s) ? s : null;
  const q0ok = !!(cal.q0 && map[UP] && map[LO] && cal.q0[map[UP]] && cal.q0[map[LO]]);
  const B = cal.B || null;
  const imu = {};
  for (const nm of names) {
    const q = r.q[nm], first = q.find((v, i) => r.ok[nm][i] && isFinite(v[0])) || [1, 0, 0, 0];
    imu[nm] = q.map((v) => rpy(qmul(qconj(first), v)));
  }
  let sp = null;
  if (q0ok) {
    const a = r.q[map[UP]], b = r.q[map[LO]], Bq = B || [1, 0, 0, 0];
    sp = new Array(n);
    for (let i = 0; i < n; i++) {
      const sa = segment(a[i], cal.q0[map[UP]], Bq), sb = segment(b[i], cal.q0[map[LO]], Bq);
      sp[i] = sa && sb ? eulerXYZ(qmul(qconj(sb), sa)) : [NaN, NaN, NaN];
    }
  }
  return { map, q0ok, B, imu, sp, names };
}

// ---------------- plots ----------------
function sizeCv(c) {
  const dpr = Math.min(2, devicePixelRatio || 1), w = Math.round(c.clientWidth * dpr), h = Math.round(c.clientHeight * dpr);
  if (c.width !== w || c.height !== h) { c.width = w; c.height = h; }
  return dpr;
}
function drawLines(c, t, cols, label) {
  const k = sizeCv(c), g = c.getContext("2d"), w = c.width, h = c.height, padT = 22 * k, padB = 16 * k;
  g.clearRect(0, 0, w, h);
  const T = t[t.length - 1] || 1;
  if (!cols) { g.fillStyle = css("--text-3"); g.font = `${12 * k}px system-ui`; g.textAlign = "center"; g.fillText(label, w / 2, h / 2); return; }
  let lo = Infinity, hi = -Infinity;
  for (const col of cols) for (const v of col) if (isFinite(v)) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
  if (!isFinite(lo)) { lo = -1; hi = 1; }
  const pad = Math.max(5, (hi - lo) * 0.08); lo -= pad; hi += pad;
  const X = (tt) => (tt / T) * w, Y = (v) => padT + (1 - (v - lo) / (hi - lo)) * (h - padT - padB);
  g.strokeStyle = css("--border"); g.lineWidth = 1;
  g.fillStyle = css("--text-3"); g.font = `${10 * k}px ui-monospace, Consolas, monospace`; g.textAlign = "left";
  for (const v of [Math.ceil(lo / 15) * 15, 0, Math.floor(hi / 15) * 15]) {
    if (v < lo || v > hi) continue;
    g.beginPath(); g.moveTo(0, Y(v)); g.lineTo(w, Y(v)); g.stroke(); g.fillText(`${v}°`, 3 * k, Y(v) - 2 * k);
  }
  for (const e of R.events) if (e.kind === "marker" && e.t != null) {
    g.setLineDash([4 * k, 4 * k]); g.strokeStyle = css("--text-3"); g.beginPath(); g.moveTo(X(e.t), padT); g.lineTo(X(e.t), h - padB); g.stroke(); g.setLineDash([]);
    g.fillText(e.text || "marker", X(e.t) + 3 * k, h - 4 * k);
  }
  const step = Math.max(1, Math.floor(t.length / w));
  ["--roll", "--pitch", "--yaw"].forEach((cv, j) => {
    const col = cols[j]; g.strokeStyle = css(cv); g.lineWidth = 1.4 * k; g.beginPath();
    let pen = false, prev = NaN;
    for (let i = 0; i < t.length; i += step) {
      const v = col[i];
      if (!isFinite(v) || (isFinite(prev) && Math.abs(v - prev) > 180)) { pen = false; prev = v; if (!isFinite(v)) continue; }
      if (pen) g.lineTo(X(t[i]), Y(v)); else { g.moveTo(X(t[i]), Y(v)); pen = true; }
      prev = v;
    }
    g.stroke();
  });
  g.strokeStyle = css("--text"); g.lineWidth = 1.5 * k;
  g.beginPath(); g.moveTo(X(R.t[cur]), 0); g.lineTo(X(R.t[cur]), h); g.stroke();
}
function drawQual() {
  const c = $("cvQual"), k = sizeCv(c), g = c.getContext("2d"), w = c.width, h = c.height, t = R.t, T = t[t.length - 1] || 1;
  g.clearRect(0, 0, w, h);
  const src = R.src;
  const rows = 1 + R.names.length, rh = (h - 22 * k) / rows, top = 22 * k;
  for (let i = 0; i < t.length; i++) {
    const x = (t[i] / T) * w, x2 = ((t[i + 1] ?? T) / T) * w;
    g.fillStyle = src && src[i] === "sd" ? css("--yaw") : css("--roll");
    g.fillRect(x, top, Math.max(1, x2 - x), rh - 2);
    R.names.forEach((n, j) => { if (!R.ok[n][i]) { g.fillStyle = css("--bad"); g.fillRect(x, top + rh * (j + 1), Math.max(1, x2 - x), rh - 2); } });
  }
  // gaps (frames missing in both copies): breaks in the frame numbers
  g.fillStyle = css("--bad");
  for (let i = 1; i < R.frame.length; i++) if (R.frame[i] - R.frame[i - 1] > R.step) g.fillRect((t[i - 1] / T) * w, top, Math.max(2, ((t[i] - t[i - 1]) / T) * w), rh - 2);
}
function drawAll() {
  if (!R) return;
  drawLines($("cvSpine"), R.t, D.sp ? [0, 1, 2].map((k) => D.sp.map((a) => a[k])) : null,
    "No calibration with this recording: do step 4 (Calibration) before recording to get spine angles.");
  const nm = $("rvImu").value;
  drawLines($("cvImu"), R.t, D.imu[nm] ? [0, 1, 2].map((k) => D.imu[nm].map((a) => a[k])) : null, "—");
  drawQual();
  $("rvClock").textContent = `${R.t[cur].toFixed(2)} s · frame ${R.frame[cur]}`;
  $("rvTime").value = Math.round((cur / Math.max(1, R.t.length - 1)) * 1000);
  pose();
}
for (const id of ["cvSpine", "cvImu", "cvQual"]) $(id).addEventListener("click", (e) => {
  if (!R) return;
  const c = e.currentTarget, f = e.offsetX / c.clientWidth, tt = f * R.t[R.t.length - 1];
  cur = idxAt(tt); drawAll();
});
function idxAt(tt) {
  let lo = 0, hi = R.t.length - 1;
  while (lo < hi) { const m = (lo + hi) >> 1; if (R.t[m] < tt) lo = m + 1; else hi = m; }
  return lo;
}
$("rvTime").addEventListener("input", () => { if (R) { cur = Math.round(($("rvTime").value / 1000) * (R.t.length - 1)); drawAll(); } });
$("rvImu").addEventListener("change", drawAll);
window.addEventListener("resize", drawAll);

// ---------------- spine ----------------
async function ensureSpine() {
  if (spine) return spine;
  try { spine = await createSpine($("rvStage")); } catch (e) { $("rvGate").textContent = "3D view unavailable: " + e.message; }
  return spine;
}
function pose() {
  if (!spine || !R) return;
  if (!D.q0ok || !D.B) { spine.pose(null); return; }
  const segQ = {};
  for (const s of SENSOR_SEGS) { const n = D.map[s]; segQ[s] = n && R.cal.q0[n] ? segment(R.q[n][cur], R.cal.q0[n], D.B) : null; }
  spine.pose(segQ);
}
$("rvView").onchange = () => spine && spine.setView($("rvView").value);

// ---------------- play ----------------
let lastTs = null, playT = 0;
function tick(ts) {
  if (!playing || !R) { lastTs = null; return; }
  if (lastTs != null) {
    playT += ((ts - lastTs) / 1000) * +$("rvSpeed").value;
    const T = R.t[R.t.length - 1];
    if (playT >= T) { playT = T; playing = false; $("rvPlay").textContent = "▶ Play"; }
    cur = idxAt(playT); drawAll();
  }
  lastTs = ts;
  requestAnimationFrame(tick);
}
$("rvPlay").onclick = () => {
  if (!R) return;
  playing = !playing;
  $("rvPlay").textContent = playing ? "❚❚ Pause" : "▶ Play";
  if (playing) { playT = R.t[cur] >= R.t[R.t.length - 1] ? 0 : R.t[cur]; requestAnimationFrame(tick); }
};
document.addEventListener("keydown", (e) => {
  if (/^(INPUT|SELECT|TEXTAREA)$/.test(document.activeElement.tagName)) return;
  if (e.code === "Space") { e.preventDefault(); $("rvPlay").click(); }
  if (R && (e.key === "ArrowRight" || e.key === "ArrowLeft")) { cur = Math.max(0, Math.min(R.t.length - 1, cur + (e.key === "ArrowRight" ? 12 : -12))); drawAll(); }
});
$("rvOpen").onclick = () => R && fetch("/api/open", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ rel: R.rel }) });

// ---------------- open ----------------
async function open(rel) {
  $("rvMeta").innerHTML = `<span class="hint">Loading ${esc(rel)}…</span>`;
  const r = await (await fetch("/api/recording?rel=" + encodeURIComponent(rel), { cache: "no-store" })).json();
  if (r.ok === false || !r.t) { $("rvMeta").innerHTML = `<span class="hint">${esc(r.error || "cannot open")}</span>`; return; }
  r.rel = rel;
  R = r; cur = 0; playing = false; $("rvPlay").textContent = "▶ Play";
  useBrace(r.names);
  D = derive(r);
  $("rvName").textContent = r.meta ? r.meta.name : rel;
  const s = r.summary || {}, m = r.meta || {};
  $("rvMeta").innerHTML = [
    ["task", `${m.task} · trial ${m.trial}`], ["date", `${m.date} · ${m.subject}`], ["length", `${(s.duration_s || 0).toFixed(1)} s · ${s.frames} frames`],
    ["missing", s.missing ? `${s.missing}${s.filled ? ` (${s.filled.from_sd} filled from ${s.sd_file}, ${s.filled.still_missing} left)` : s.sd_file ? ` (SD copy ${s.sd_file} not fetched)` : ""}` : "none"],
    ["markers", s.markers || 0], ["data", r.source + (r.step > 1 ? ` (every ${r.step}th frame)` : "")],
  ].map(([k, v]) => `<span>${k} <b>${esc(v)}</b></span>`).join("");
  $("rvImu").innerHTML = r.names.map((n) => `<option>${esc(n)}</option>`).join("");
  $("ttlSpine").textContent = D.sp ? `Spine angles: ${D.map[UP]} relative to ${D.map[LO]} (flexion, lateral, axial)${D.B ? "" : " — no forward bend: sensor axes"}` : "Spine angles";
  for (const id of ["rvPlay", "rvTime", "rvOpen"]) $(id).disabled = false;
  const cal = r.cal;
  $("rvCalSrc").textContent = cal ? `Calibration saved with the recording (${cal.when ? new Date(cal.when).toLocaleString() : "time unknown"})${cal.B ? "" : ", without the forward bend"}.` : "No spine_cal.json in this recording.";
  await ensureSpine();
  if (spine) {
    spine.markSensors();
    spine.setHeight(cal && cal.height_cm ? cal.height_cm : 0);
    $("rvGate").classList.toggle("hidden", D.q0ok && !!D.B);
    $("rvGate").textContent = D.q0ok ? "This recording's calibration has no forward bend, so the spine cannot be posed." :
      "No calibration with this recording: do step 4 (Calibration) before recording.";
    $("rvGate").style.display = D.q0ok && D.B ? "none" : "";
  }
  drawList();
  drawAll();
}
window.addEventListener("hashchange", () => { const rel = decodeURIComponent(location.hash.slice(1)); if (rel) open(rel); });

await loadList();
const first = decodeURIComponent(location.hash.slice(1));
if (first) open(first); else if (items.length) location.hash = encodeURIComponent(items[0].rel);
