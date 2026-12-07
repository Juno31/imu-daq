// Review page: open a finished recording, plot its IMU signals, replay the spine model.
// Copy of the IMU DAQ GUI's review.js (same layout); data come from /api/review (imu_wireless/host/review_data.py).
// EMG: the trial's Delsys Trigno EMG (review_data.py _emg); the card stays hidden when D.emg is null.
import { createSpine, segment, eulerXYZ, qmul, qconj, SENSOR_SEGS, UP, LO, ANGLES, useBrace } from "/static/spinemodel.js";
import { alignQ, spineAngles } from "/static/spinemath.js";

const $ = (id) => document.getElementById(id);
const RAD2DEG = 180 / Math.PI;
const LS = {
  get(k, d) { try { const v = localStorage.getItem("rv." + k); return v == null ? d : JSON.parse(v); } catch { return d; } },
  set(k, v) { try { localStorage.setItem("rv." + k, JSON.stringify(v)); } catch { } },
};
const css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();

let TASKS = [];
let SESS = [], D = null, cur = 0, full = [0, 1], view = [0, 1], playing = false, speed = 1;
let imuMode = LS.get("imuMode", "ang"), emgMode = LS.get("emgMode", "raw"), emgScale = LS.get("emgScale", "each");
let emgOnly = false, anyway = false, spine = null, spineReady = null, tracks = [], der = null, loadSeq = 0;

// ---------------- toasts ----------------
function toast(text, bad) {
  const el = document.createElement("div");
  el.className = "tst" + (bad ? " bad" : "");
  el.innerHTML = `<span class="ti">${bad ? "!" : '<i class="ic ic-check" aria-hidden="true"></i>'}</span><span class="tm"></span><span></span><button class="tx">×</button>`;
  el.querySelector(".tm").textContent = text;
  el.querySelector(".tx").onclick = () => el.remove();
  $("toasts").appendChild(el);
  setTimeout(() => el.remove(), bad ? 8000 : 4000);
}

// ---------------- recordings list ----------------
async function loadList() {
  try { SESS = (await (await fetch("/api/sessions")).json()).sessions || []; } catch { SESS = []; toast("Server not reachable", true); }
  renderList();
}
function sessTitle(s) {
  if (s.task === "static_cal") return "Static calibration";
  if (s.task === "jigcal") return `Six-face jig calibration · trial ${String(s.trial_n).padStart(2, "0")}`;
  if (s.emg_only) return `${s.task_name || s.task} · rep ${String(s.trial_n).padStart(2, "0")}`;   // EMG offset, MVC, RVC (no IMU)
  const tk = TASKS.find((x) => x.key === s.task);
  if (s.task) return `${tk ? tk.name : s.task_name || s.task} · trial ${String(s.trial_n).padStart(2, "0")}`;
  return [s.subject, s.trial].filter(Boolean).join(" · ") || s.name;
}
function renderList() {
  const box = $("rvSessions"), q = $("rvSearch").value.trim().toLowerCase(), showCal = $("rvShowCal").checked;
  const list = SESS.filter((s) => (showCal || (s.task !== "static_cal" && s.task !== "jigcal")) &&
    (!q || `${s.rel || s.name} ${s.subject} ${s.trial} ${s.task} ${s.notes}`.toLowerCase().includes(q)));
  $("rvCount").textContent = SESS.length ? String(list.length) : "";
  box.innerHTML = "";
  if (!list.length) { box.innerHTML = `<div class="empty">${SESS.length ? "No match." : "No recordings yet."}</div>`; return; }
  let grp = "";
  for (const s of list) {
    const g = s.date && s.subject_id ? `${s.date} · ${s.subject_id}` : "older recordings";
    if (g !== grp) {
      grp = g; const h = document.createElement("div"); h.className = "sessgroup"; h.textContent = g; box.appendChild(h);
      if (s.date && s.subject_id) sdGroupUi(box, h, s.date, s.subject_id);
    }
    const el = document.createElement("button");
    el.className = "rv-sess" + (D && D.meta.rel === s.rel ? " on" : "");
    let tag = s.missing ? (s.filled ? `<span class="pill ok tag">SD filled</span>` : `<span class="pill warn tag">${s.missing} missing</span>`)
      : `<span class="pill ok tag">complete</span>`;
    if (s.sync === true) tag = `<span class="pill ok tag">SYNC <i class="ic ic-check" aria-hidden="true"></i></span>`;
    else if (s.sync === false) tag = `<span class="pill bad tag">SYNC <i class="ic ic-x" aria-hidden="true"></i></span>`;
    if (s.emg_only) tag = `<span class="pill tag">EMG only</span>`;
    if (s.no_imu) tag = `<span class="pill tag" title="Recorded with IMU recording off: EMG / video only">no IMU</span>`;
    if (s.aborted) tag = `<span class="pill warn tag">ABORTED</span>`;
    el.innerHTML = `<span class="who"></span>${tag}<span class="meta"></span>`;
    el.querySelector(".who").textContent = sessTitle(s);
    el.querySelector(".meta").textContent = s.emg_only ? `${(s.started || "").slice(11, 16)} · ${s.duration_s ?? 0} s · ${(s.samples ?? 0).toLocaleString()} EMG samples` + (s.notes ? ` · ${s.notes}` : "")
      : s.no_imu ? `${(s.started || "").slice(11, 16)} · ${s.duration_s ?? 0} s · ${s.samples ? `${s.samples.toLocaleString()} EMG samples` : "video"}`
      : `${(s.started || "").slice(11, 16)} · ${s.duration_s ?? 0} s · ${(s.frames ?? 0).toLocaleString()} frames` + (s.missing ? ` · ${s.missing} missing` : "");
    el.title = s.rel || s.name;
    el.onclick = () => openRec(s.rel);
    box.appendChild(el);
    // the Teensy's SD copy (same frames, nothing lost on the link): fetch it when it is not in the folder yet
    if (s.sd_file && s.rel && !(s.files || []).some((f) => f.name.startsWith("sd_"))) {
      const b = document.createElement("button");
      b.className = "btn small ghost rv-fetch";
      b.title = `Download ${s.sd_file} from the Teensy's SD card into this recording's folder` + (s.missing ? " and fill the missing frames" : "");
      b.innerHTML = `<i class="ic ic-download" aria-hidden="true"></i>`; b.append(`Fetch SD copy · ${s.sd_file}`);
      b.onclick = () => fetchSd(s.rel, b);
      box.appendChild(b);
    }
    // GoPro video recorded but not copied into the folder: copy it from the camera's SD card
    if (s.video && s.video.cams && !s.video.mp4 && s.rel) {
      const b = document.createElement("button");
      b.className = "btn small ghost rv-fetch vid";
      b.title = "Copy this trial's GoPro video from the camera's SD card (camera on USB, connected in Settings)";
      b.innerHTML = `<i class="ic ic-download" aria-hidden="true"></i>Fetch video from GoPro`;
      b.onclick = () => fetchVideo(s.rel, b);
      box.appendChild(b);
    }
  }
}

// ---------------- every SD copy of one session (date + subject) ----------------
// The Teensy's SD card holds every frame of every board recording; one button per session fetches all copies that
// are not in their folders yet, one after the other (server: fetch_sd_all), checks each against the frames that
// arrived over the link and fills the gaps. BATCH = the server's running / last run (state.sd_batch).
let BATCH = null, batchPoll = false, batchHide = "";
const sdHas = (s) => (s.files || []).some((f) => f.name.startsWith("sd_"));
const batchKey = (b) => `${b.date}|${b.subject}|${b.t0}`;
function sdGroupUi(box, head, date, subject) {
  const recs = SESS.filter((s) => s.date === date && s.subject_id === subject && s.sd_file && s.rel);
  if (!recs.length) return;
  const todo = recs.filter((s) => !sdHas(s)).length;
  const mine = BATCH && BATCH.date === date && BATCH.subject === subject ? BATCH : null;
  const b = document.createElement("button");
  b.className = "btn small ghost rv-sdall";
  if (mine && mine.running) {
    const n = mine.items.filter((i) => i.state !== "have").length, k = mine.items.filter((i) => ["fetched", "filled", "failed", "not_fetched"].includes(i.state)).length;
    b.dataset.run = "1";
    b.title = "Stop after aborting the running download; what was fetched stays";
    b.textContent = mine.cancel ? "Cancelling…" : `Cancel · ${Math.min(k + 1, n)} / ${n}`;
    b.disabled = !!mine.cancel;
    b.onclick = async () => { b.disabled = true; b.textContent = "Cancelling…"; try { await fetch("/api/fetch_sd_all/cancel", { method: "POST" }); } catch { /* the poll shows the state */ } };
  } else if (todo) {
    b.title = `Download the Teensy's SD copy of the ${todo} recording${todo > 1 ? "s" : ""} of this session that ${todo > 1 ? "have" : "has"} none yet, ` +
      "check each against the frames that arrived over the link, and fill the missing frames";
    b.innerHTML = `<i class="ic ic-download" aria-hidden="true"></i>`; b.append(`Fetch all SD · ${todo}`);
    b.disabled = !!(BATCH && BATCH.running);
    b.onclick = () => fetchSdAll(date, subject, b);
  } else {
    b.disabled = true; b.title = `The SD copy of all ${recs.length} board recordings of this session is on the PC`;
    b.innerHTML = `<i class="ic ic-check" aria-hidden="true"></i>`; b.append(`SD ${recs.length} / ${recs.length}`);
  }
  head.appendChild(b);
  if (!mine || batchHide === batchKey(mine)) return;
  // progress while it runs, then the result (until closed or the server restarts)
  const it = mine.items, n = (...st) => it.filter((i) => st.includes(i.state)).length, sum = (k) => it.reduce((a, i) => a + (i[k] || 0), 0);
  const el = document.createElement("div");
  el.className = "rv-sdsum" + (mine.running ? "" : n("failed", "not_fetched") ? " bad" : " ok");
  const line = (t, cls) => { const d = document.createElement("div"); if (cls) d.className = cls; d.textContent = t; el.appendChild(d); return d; };
  if (mine.running) {
    const cur = it.find((i) => i.rel === mine.current);
    line(cur ? `${cur.state === "fill" ? "Filling" : "Fetching"} ${cur.sd_file} · ${cur.name}` : "Working…", "t").id = "rvSdNow";
    line(`${n("fetched", "filled")} done · ${n("failed")} failed · ${n("todo", "fill")} to go`);
  } else {
    const x = document.createElement("button"); x.className = "tx"; x.textContent = "×"; x.title = "Close";
    x.onclick = () => { batchHide = batchKey(mine); renderList(); };
    el.appendChild(x);
    const part = mine.cancel ? " (cancelled)" : mine.stopped ? ` (stopped: ${mine.stopped})` : "";
    line(`SD fetch${part}: ${n("fetched")} fetched · ${n("have", "filled")} already here · ${n("failed")} failed` +
      (n("not_fetched") ? ` · ${n("not_fetched")} not fetched` : ""), "t");
    line(`${sum("from_sd").toLocaleString()} missing frames filled · ${sum("still_missing").toLocaleString()} still missing`);
    const chk = it.filter((i) => i.verified === true), odd = it.filter((i) => i.q_mismatch || i.sd_gaps || i.verified === null && ["fetched", "filled", "have"].includes(i.state));
    if (chk.length) line(`${chk.length} cop${chk.length > 1 ? "ies" : "y"} checked against the link frames: ` +
      (odd.length ? `${odd.length} with a remark` : "same time stamps and quaternions"));
    for (const i of odd) line(`${i.name}: ` + [i.verified === null ? "no frame in common with the link data, not checkable" : "",
      i.q_mismatch ? `${i.q_mismatch} of ${i.overlap} common frames differ` : "", i.sd_gaps ? `${i.sd_gaps} frames missing in the SD file` : ""].filter(Boolean).join(", "), "w");
    for (const i of it.filter((i) => i.state === "failed")) line(`${i.name} (${i.sd_file}): ${i.error}`, "e");
  }
  box.appendChild(el);
}
async function fetchSdAll(date, subject, b) {
  b.disabled = true;
  let j;
  try { j = await (await fetch("/api/fetch_sd_all", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ date, subject }) })).json(); }
  catch { j = { ok: false, error: "server not reachable" }; }
  if (!j.ok) { toast(j.error || "SD fetch failed", true); b.disabled = false; return; }
  batchHide = "";
  watchBatch();
}
async function watchBatch() {                  // also on page load: a run started before the page was opened
  if (batchPoll) return;
  batchPoll = true;
  let sig = "";
  try {
    for (;;) {
      let st;
      try { st = await (await fetch("/api/state", { cache: "no-store" })).json(); } catch { await new Promise((r) => setTimeout(r, 1500)); continue; }
      const was = BATCH && BATCH.running;
      BATCH = st.sd_batch || null;
      if (!BATCH) return;
      const now = BATCH.items.map((i) => i.state).join() + BATCH.current + BATCH.cancel + BATCH.running;
      if (!BATCH.running) {
        if (was) {
          const bad = BATCH.items.filter((i) => i.state === "failed" || i.state === "not_fetched").length;
          toast(bad ? `SD fetch ended: ${bad} recording${bad > 1 ? "s" : ""} without a copy` : "SD copies of the session are on the PC", !!bad);
          await loadList();
          if (D && BATCH.items.some((i) => i.rel === D.meta.rel && (i.state === "fetched" || i.state === "filled"))) openRec(D.meta.rel);
        } else renderList();
        return;
      }
      if (now !== sig) { sig = now; await loadList(); }
      const d = st.dump, el = $("rvSdNow"), cur = BATCH.items.find((i) => i.rel === BATCH.current);
      if (el && cur && d && d.rel === cur.rel && d.size) el.textContent = `Fetching ${cur.sd_file} · ${Math.round(100 * (d.got || 0) / d.size)} % · ${cur.name}`;
      await new Promise((r) => setTimeout(r, 700));
    }
  } finally { batchPoll = false; }
}

async function fetchVideo(rel, b) {
  const label = b.innerHTML;
  b.disabled = true; b.textContent = "Asking the camera…";
  let j;
  try { j = await (await fetch("/api/gopro/fetch", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ rel }) })).json(); }
  catch { j = { ok: false, error: "server not reachable" }; }
  if (!j.ok) { toast(j.error || "Video fetch failed", true); b.disabled = false; b.innerHTML = label; return; }
  const want = new Set(j.cams || []);
  for (;;) {                                   // progress from the server state until every camera is done
    await new Promise((r) => setTimeout(r, 700));
    let st;
    try { st = await (await fetch("/api/state", { cache: "no-store" })).json(); } catch { continue; }
    const dls = ((st.gopro && st.gopro.cams) || []).filter((c) => want.has(c.name) && c.download).map((c) => c.download);
    const busy = dls.filter((d) => d.state === "waiting" || d.state === "downloading");
    if (busy.length) {
      const done = busy.reduce((a, d) => a + (d.done || 0), 0), tot = busy.reduce((a, d) => a + (d.total || 0), 0);
      b.textContent = tot ? `Copying video ${Math.round(100 * done / tot)} %` : `Copying video ${(done / 1e6).toFixed(0)} MB`;
      continue;
    }
    const errs = dls.filter((d) => d.state === "error").map((d) => d.error);
    if (errs.length) toast("Video fetch: " + errs.join("; "), true); else toast("Video saved in the recording folder");
    await loadList();
    if (D && D.meta.rel === rel) openRec(rel);
    return;
  }
}

async function fetchSd(rel, b) {
  b.disabled = true; b.textContent = "Asking the board…";
  let j;
  try { j = await (await fetch("/api/fetch_sd", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify({ rel }) })).json(); }
  catch { j = { ok: false, error: "server not reachable" }; }
  if (!j.ok) { toast(j.error || "SD fetch failed", true); b.disabled = false; b.innerHTML = `<i class="ic ic-download" aria-hidden="true"></i>Fetch SD copy (try again)`; return; }
  for (;;) {                                   // progress from the server state until the download ends
    await new Promise((r) => setTimeout(r, 700));
    let st;
    try { st = await (await fetch("/api/state", { cache: "no-store" })).json(); } catch { continue; }
    const d = st.dump;
    if (d && d.rel === rel) { b.textContent = `Fetching SD ${Math.round(100 * (d.got || 0) / (d.size || 1))} %`; continue; }
    const last = st.last_dump;
    if (last && last.rel === rel && last.ok === null) { b.textContent = "Saving and filling gaps…"; continue; }
    if (last && last.error) toast(`SD fetch: ${last.error}`, true); else toast("SD copy saved in the recording folder");
    await loadList();
    if (D && D.meta.rel === rel) openRec(rel);   // reload the open recording (gaps may be filled now)
    return;
  }
}

// ---------------- open a recording ----------------
async function openRec(rel) {
  const my = ++loadSeq;
  pause();
  $("rvTitle").textContent = "Loading " + rel + "…";
  let j;
  try { j = await (await fetch("/api/review?rel=" + encodeURIComponent(rel))).json(); }
  catch (e) { j = { ok: false, error: e.message }; }
  if (my !== loadSeq) return;                 // a newer click won
  if (!j.ok) { toast("Cannot open: " + (j.error || "unknown error"), true); $("rvTitle").textContent = rel; return; }
  D = j; anyway = false;
  // spine_cal.json's q0 / B are in the jig-aligned frame (3a): put the recorded quaternions in it too
  // an IMU that restarted during this trial and was re-zeroed later: its new offset from the restart on (align_after)
  if (D.imu && D.cal && D.cal.align) for (const [n, p] of Object.entries(D.imu.pods)) if (p.q) {
    const aa = (D.cal.align_after || {})[n];
    p.q = p.q.map((q, i) => (aa && D.imu.t[i] >= aa.t ? alignQ({ [n]: aa.align }, n, q) : alignQ(D.cal.align, n, q)));
  }
  if (D.imu && useBrace(Object.keys(D.imu.pods)) && spine) spine.markSensors();   // 8-IMU brace or 6-IMU set
  LS.set("last", rel);
  history.replaceState(null, "", "/review?rel=" + encodeURIComponent(rel));
  const ts = [];
  if (D.imu && D.imu.t.length) ts.push(D.imu.t[0], D.imu.t[D.imu.t.length - 1]);
  if (D.emg) ts.push(D.emg.t0, D.emg.t0 + D.emg.n_samples / D.emg.rate_hz);
  if (!ts.length && D.meta.no_imu && +D.meta.duration_s > 0) ts.push(0, +D.meta.duration_s);   // video only: start .. stop on the PC clock
  full = ts.length ? [Math.min(...ts), Math.max(...ts)] : [0, 1];
  view = full.slice(); cur = D.imu && D.imu.t.length ? D.imu.t[0] : full[0];
  $("rvEmpty").classList.add("hidden"); $("rvBody").classList.remove("hidden");
  // EMG normalization captures (rest / MVC / RVC): EMG only, no spine model, angles or IMU
  emgOnly = String(D.meta.task || "").startsWith("emg_");
  // a trial recorded with IMU recording off (meta.no_imu) has no IMU either: the same layout, with its video if any
  $("rvBody").classList.toggle("emgonly", emgOnly || !!D.meta.no_imu);
  renderInfo(); derive(); buildTracks(); renderList(); setupVideo();
  loadMag(rel, my);
  update(true);                               // plots do not wait for the 3D model
  await spineReady;
  if (my !== loadSeq || !spine) return;
  spine.setHeight(D.cal && D.cal.height_cm ? D.cal.height_cm : 0);
  updateSpine();
}

function renderInfo() {
  const m = D.meta;
  const title = m.task_name ? `${m.task_name} · ${String(m.task || "").startsWith("emg_") ? "rep" : "trial"} ${String(m.trial ?? "").padStart(2, "0")}` : (m.session || m.rel);
  $("rvName").textContent = title;
  $("rvRel").textContent = m.rel;
  $("rvTitle").textContent = `${m.subject || ""} · ${title}`;
  const st = [
    ["Subject", m.subject || "—"], ["Started", (m.started || "—").slice(0, 16)], ["Duration", m.duration_s != null ? `${m.duration_s} s` : "—"],
    ["Frames", (m.frames_received ?? 0).toLocaleString()], ["Missing", String(m.missing_frames ?? 0), m.missing_frames && m.sd_state !== "good" ? "bad" : ""],
    ["SD copy", m.sd_note || "—", m.sd_state === "bad" ? "bad" : m.sd_state === "good" ? "good" : ""],
    ["Markers", String((D.events || []).filter((e) => e.type === "marker").length)],
  ];
  if (m.no_imu) st.splice(3, 3, ["IMU", "not recorded"]);
  $("rvStats").innerHTML = "";
  for (const [k, v, c] of st) {
    const d = document.createElement("div");
    d.innerHTML = `<dt></dt><dd></dd>`; d.firstChild.textContent = k; d.lastChild.textContent = v;
    if (c) d.lastChild.className = c;
    $("rvStats").appendChild(d);
  }
  $("rvNotes").textContent = [m.notes ? "Notes: " + m.notes : "", m.aborted ? "This recording was aborted." : ""].filter(Boolean).join(" · ");
  $("rvOpenFolder").onclick = () => fetch("/api/open", { method: "POST", headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ rel: m.rel }) }).then((r) => r.json()).then((j) => { if (!j.ok) toast(j.error || "Could not open the folder", true); });
}

// ---------------- derived signals ----------------
function calState() {
  const c = D.cal, names = D.imu ? Object.keys(D.imu.pods) : [];
  const map = c && c.map && names.includes(c.map[UP]) && names.includes(c.map[LO]) ? { ...c.map }
    : names.includes(UP) && names.includes(LO) ? { [UP]: UP, [LO]: LO } : { [UP]: names[0], [LO]: names[1] };
  for (const s of SENSOR_SEGS) if (!map[s] && names.includes(s)) map[s] = s;   // pods named after their segment
  const q0ok = !!(c && c.q0 && map[UP] && map[LO] && c.q0[map[UP]] && c.q0[map[LO]]);
  const B = c && c.B ? c.B : null;
  return { map, q0ok, B, live: q0ok && (!!B || anyway), names };
}

function derive() {
  der = { pods: {}, rel: null };
  if (!D.imu) return;
  const cs = calState(), n = D.imu.t.length;
  for (const [name, p] of Object.entries(D.imu.pods)) {
    if (!p.q) continue;
    const q0 = cs.q0ok && D.cal.q0[name] ? D.cal.q0[name] : p.q.find((q) => isFinite(q[0]));
    const B = cs.B && cs.q0ok ? cs.B : null;
    const a = [[], [], []];
    for (let i = 0; i < n; i++) {
      const s = segment(p.q[i], q0, B), e = s ? eulerXYZ(s) : [NaN, NaN, NaN];
      a[0].push(e[0]); a[1].push(e[1]); a[2].push(e[2]);
    }
    der.pods[name] = { ang: a, ref: cs.q0ok && D.cal.q0[name] ? (B ? "body axes, from standing" : "sensor axes, from standing") : "from the first frame" };
  }
  if (cs.live) {
    const A = D.imu.pods[cs.map[UP]].q, Bq = D.imu.pods[cs.map[LO]].q, B = cs.B || [1, 0, 0, 0];
    const r = [[], [], []];
    for (let i = 0; i < n; i++) {
      const a = segment(A[i], D.cal.q0[cs.map[UP]], B), b = segment(Bq[i], D.cal.q0[cs.map[LO]], B);
      const e = a && b ? eulerXYZ(qmul(qconj(b), a)) : [NaN, NaN, NaN];
      r[0].push(e[0]); r[1].push(e[1]); r[2].push(e[2]);
    }
    der.rel = r;
  }
}

// ---------------- tracks (one canvas per signal row) ----------------
function makeTrack(parent, label, sub, opts) {
  const el = document.createElement("div");
  el.className = "rv-track" + (opts.cls ? " " + opts.cls : "");
  el.innerHTML = `<div class="rv-tl"><b></b><small></small><span class="rv-val mono"></span></div><div class="rv-cvwrap"><canvas></canvas><div class="rv-cur"></div></div>`;
  el.querySelector("b").textContent = label;
  el.querySelector("small").textContent = sub || "";
  parent.appendChild(el);
  const t = { el, cv: el.querySelector("canvas"), curEl: el.querySelector(".rv-cur"), val: el.querySelector(".rv-val"), ...opts };
  tracks.push(t);
  return t;
}

function idxAt(arr, t) {                      // last index with arr[i] <= t
  let lo = 0, hi = arr.length - 1;
  if (!arr.length || t <= arr[0]) return 0;
  if (t >= arr[hi]) return hi;
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (arr[m] <= t) lo = m; else hi = m; }
  return lo;
}

const COLORS = ["--roll", "--pitch", "--yaw"];
function seriesTrack(parent, label, sub, getY, unit, fmt, minRange) {
  return makeTrack(parent, label, sub, {
    draw(g, W, H) {
      const t = D.imu.t, i0 = Math.max(0, idxAt(t, view[0]) - 1), i1 = Math.min(t.length - 1, idxAt(t, view[1]) + 1);
      const ys = [0, 1, 2].map(getY);
      let lo = Infinity, hi = -Infinity;
      for (const y of ys) for (let i = i0; i <= i1; i++) { const v = y[i]; if (isFinite(v)) { if (v < lo) lo = v; if (v > hi) hi = v; } }
      if (!isFinite(lo)) { lo = -1; hi = 1; }
      const mid = (lo + hi) / 2, half = Math.max(minRange / 2, (hi - lo) / 2 * 1.1);
      lo = mid - half; hi = mid + half;
      zeroAndGrid(g, W, H, lo, hi, unit);
      const X = (tt) => ((tt - view[0]) / (view[1] - view[0])) * W, Y = (v) => H - 3 - ((v - lo) / (hi - lo)) * (H - 6);
      ys.forEach((y, k) => {
        g.strokeStyle = css(COLORS[k]); g.lineWidth = 1.4; g.beginPath();
        let pen = false;
        for (let i = i0; i <= i1; i++) {
          const v = y[i]; if (!isFinite(v)) { pen = false; continue; }
          const x = X(t[i]), yy = Y(v);
          if (pen) g.lineTo(x, yy); else { g.moveTo(x, yy); pen = true; }
        }
        g.stroke();
      });
    },
    value(tt) { const i = idxAt(D.imu.t, tt); return [0, 1, 2].map((k) => fmt(getY(k)[i])).join("  "); },
  });
}

function zeroAndGrid(g, W, H, lo, hi, unit) {
  g.strokeStyle = css("--border"); g.lineWidth = 1;
  timeGrid(g, W, H);
  if (lo < 0 && hi > 0) {
    const y = H - 3 - ((0 - lo) / (hi - lo)) * (H - 6);
    g.beginPath(); g.moveTo(0, y); g.lineTo(W, y); g.stroke();
  }
  g.fillStyle = css("--text-3"); g.font = "10px " + css("--mono");
  g.fillText(`${fmtNum(hi)} ${unit}`, 4, 11); g.fillText(`${fmtNum(lo)}`, 4, H - 4);
}
const fmtNum = (v) => Math.abs(v) >= 100 ? v.toFixed(0) : Math.abs(v) >= 10 ? v.toFixed(1) : v.toFixed(2);

function tickStep(span, px) {
  const raw = span / Math.max(1, px / 90);
  const p = Math.pow(10, Math.floor(Math.log10(raw)));
  return [1, 2, 5, 10].map((m) => m * p).find((s) => s >= raw) || raw;
}
function timeGrid(g, W, H) {
  const s = tickStep(view[1] - view[0], W);
  g.save(); g.strokeStyle = css("--border"); g.globalAlpha = 0.55; g.setLineDash([2, 4]); g.beginPath();
  for (let t = Math.ceil(view[0] / s) * s; t <= view[1]; t += s) {
    const x = ((t - view[0]) / (view[1] - view[0])) * W; g.moveTo(x, 0); g.lineTo(x, H);
  }
  g.stroke(); g.restore();
  // markers
  for (const e of D.events || []) {
    if (e.type !== "marker" || e.t == null || e.t < view[0] || e.t > view[1]) continue;
    const x = ((e.t - view[0]) / (view[1] - view[0])) * W;
    g.save(); g.strokeStyle = css("--accent"); g.lineWidth = 1.2; g.beginPath(); g.moveTo(x, 0); g.lineTo(x, H); g.stroke(); g.restore();
  }
}

function axisTrack(parent) {
  return makeTrack(parent, "", "", {
    cls: "axis",
    draw(g, W, H) {
      const s = tickStep(view[1] - view[0], W), dec = s < 0.01 ? 3 : s < 0.1 ? 2 : s < 1 ? 1 : 0;
      g.fillStyle = css("--text-3"); g.font = "10.5px " + css("--mono"); g.textAlign = "center";
      const mx = (D.events || []).filter((e) => e.type === "marker" && e.t != null).map((e) => ((e.t - view[0]) / (view[1] - view[0])) * W);
      for (let t = Math.ceil(view[0] / s) * s; t <= view[1] + 1e-9; t += s) {
        const x = ((t - view[0]) / (view[1] - view[0])) * W, cx = Math.min(W - 18, Math.max(18, x));
        if (mx.some((m) => cx + 18 > m && cx - 18 < m + 40)) continue;          // a marker label sits here
        g.fillText(t.toFixed(dec) + " s", Math.min(W - 18, Math.max(18, x)), 12);
      }
      for (const e of D.events || []) {
        if (e.type !== "marker" || e.t == null || e.t < view[0] || e.t > view[1]) continue;
        const x = ((e.t - view[0]) / (view[1] - view[0])) * W;
        g.fillStyle = css("--accent"); g.textAlign = "left"; g.fillText((e.detail || "marker").slice(0, 24), x + 3, 12);
      }
    },
    value() { return ""; },
  });
}

// EMG rows use the design of the live EMG graph in step 5 · MVC / RVC (app.js drawEmg, .emgrow): the same panel, trace
// colours (raw --roll, RMS --accent), "±x mV" label on a 1-2-5 full scale, µV / mV RMS readout and cue shading.
const EMG_NICE = [0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10];
const emgNice = (m) => EMG_NICE.find((x) => x >= m) || +m.toPrecision(2);
const emgRms = (v) => v < 1 ? `${(v * 1000).toFixed(0)} µV` : `${v.toFixed(2)} mV`;
function emgPhases(g, W, H) {                 // MVC / RVC reps: "get ready" and the contraction shaded like the live view
  if (!emgOnly) return;
  const ev = (D.events || []).filter((e) => e.t != null), X = (t) => ((t - view[0]) / (view[1] - view[0])) * W;
  const at = (d) => (ev.find((e) => e.detail === d) || {}).t;
  const end = D.emg.t0 + D.emg.n_samples / D.emg.rate_hz, rd = at("get ready"), go = at("start"), rx = at("stop");
  const band = (t0, t1, fill) => { const x0 = Math.max(0, X(t0)), x1 = Math.min(W, X(t1)); if (x1 > x0) { g.fillStyle = css(fill); g.fillRect(x0, 0, x1 - x0, H); } };
  if (rd != null && go != null) band(rd, go, "--warn-soft");
  if (rd == null && go != null && go - D.emg.t0 < 0.25 && (rx == null || end - rx < 0.25)) return;   // by-hand rep: all of it is the contraction
  if (go != null) { band(go, rx ?? end, "--bad-soft"); const x = X(go); if (x >= 0 && x <= W) { g.fillStyle = css("--bad"); g.fillRect(x, 0, 1.5, H); } }
}
function emgLabel(g, txt) {                   // drawn last, on a plate, so a marker line can't cut through the digits
  g.font = "10px " + css("--mono"); g.textAlign = "left";
  const w = g.measureText(txt).width;
  g.fillStyle = css("--surface-2"); g.globalAlpha = 0.85; g.fillRect(2, 2, w + 6, 13); g.globalAlpha = 1;
  g.fillStyle = css("--text-3"); g.fillText(txt, 5, 12);
}
function emgTrack(parent, ch, gmax) {
  const max = (k) => emgNice(emgScale === "same" ? gmax[k] : chanMax(ch, k));
  return makeTrack(parent, ch.name, `${ch.side ? ch.side + " " : ""}${ch.muscle || ""}`.trim(), {
    cls: "emg",
    draw(g, W, H) {
      const e = D.emg, b = e.bin_s, n = ch.min.length;
      const i0 = Math.max(0, Math.floor((view[0] - e.t0) / b)), i1 = Math.min(n - 1, Math.ceil((view[1] - e.t0) / b));
      const X = (i) => ((e.t0 + (i + 0.5) * b - view[0]) / (view[1] - view[0])) * W;
      emgPhases(g, W, H);
      timeGrid(g, W, H);
      const sp = view[1] - view[0], span = sp < 1 ? `${(sp * 1000).toFixed(0)} ms` : `${+sp.toFixed(1)} s`;
      let label;
      if (emgMode === "norm" && ch.ref_mv) {           // % of the saved MVC / RVC
        const pct = ch.rms.map((v) => (v / ch.ref_mv) * 100);
        let m = 100; for (let i = i0; i <= i1; i++) if (pct[i] > m) m = pct[i];
        const Y = (v) => H - 2 - (v / m) * (H - 4);
        label = `0–${m.toFixed(0)} %${ch.ref_kind || "MVC"} · ${span}`;
        g.strokeStyle = css("--border"); g.lineWidth = 1; g.beginPath(); g.moveTo(0, H - 2); g.lineTo(W, H - 2); g.stroke();
        g.save(); g.strokeStyle = css("--border-strong"); g.setLineDash([3, 3]); g.beginPath(); g.moveTo(0, Y(100)); g.lineTo(W, Y(100)); g.stroke(); g.restore();
        g.strokeStyle = css("--accent"); g.lineWidth = 1; g.beginPath();
        for (let i = i0; i <= i1; i++) { const x = X(i), y = Y(pct[i]); if (i === i0) g.moveTo(x, y); else g.lineTo(x, y); }
        g.stroke();
      } else if (emgMode === "rms" || emgMode === "norm") {
        const m = max("rms"), Y = (v) => H - 2 - Math.min(1, v / m) * (H - 4);
        label = `0–${m} mV · ${span}`;
        g.strokeStyle = css("--border"); g.lineWidth = 1; g.beginPath(); g.moveTo(0, H - 2); g.lineTo(W, H - 2); g.stroke();
        g.strokeStyle = css("--accent"); g.lineWidth = 1; g.beginPath();
        for (let i = i0; i <= i1; i++) { const x = X(i), y = Y(ch.rms[i]); if (i === i0) g.moveTo(x, y); else g.lineTo(x, y); }
        g.stroke();
      } else {
        const m = max("raw"), Y = (v) => H / 2 - Math.max(-1, Math.min(1, v / m)) * (H / 2 - 2);
        label = `±${m} mV · ${span}`;
        g.strokeStyle = css("--border"); g.lineWidth = 1; g.beginPath(); g.moveTo(0, H / 2); g.lineTo(W, H / 2); g.stroke();
        g.strokeStyle = css("--roll"); g.lineWidth = 1; g.beginPath();
        // envelope per pixel column (min..max of the bins in it), drawn as one filled band: continuous at any zoom,
        // like the live view, also when a bin is wider than a pixel
        const cols = []; let px = null, lo = 0, hi = 0;
        const flush = () => { if (px != null) cols.push([px, lo, hi]); };
        for (let i = i0; i <= i1; i++) {
          const x = Math.floor(X(i));
          if (x !== px) { flush(); px = x; lo = ch.min[i]; hi = ch.max[i]; }
          else { lo = Math.min(lo, ch.min[i]); hi = Math.max(hi, ch.max[i]); }
        }
        flush();
        if (cols.length) {
          g.fillStyle = css("--roll"); g.lineJoin = "round"; g.beginPath();
          cols.forEach(([x, , h], j) => { const y = Y(h); if (j) g.lineTo(x + 0.5, y); else g.moveTo(x + 0.5, y); });
          for (let j = cols.length - 1; j >= 0; j--) g.lineTo(cols[j][0] + 0.5, Y(cols[j][1]));
          g.closePath(); g.fill(); g.stroke();
        }
      }
      emgLabel(g, label);
    },
    value(tt) {
      const i = Math.max(0, Math.min(ch.rms.length - 1, Math.floor((tt - D.emg.t0) / D.emg.bin_s)));
      if (emgMode === "norm" && ch.ref_mv) return `${((ch.rms[i] / ch.ref_mv) * 100).toFixed(1)} %${ch.ref_kind || "MVC"}`;
      return `RMS ${emgRms(ch.rms[i])}` + (emgMode === "norm" ? " · no reference" : "");
    },
  });
}
const _cm = new WeakMap();
function chanMax(ch, k) {                     // robust full-scale: 99.9th percentile of |signal|
  let m = _cm.get(ch); if (!m) { m = {}; _cm.set(ch, m); }
  if (m[k] == null) {
    const v = k === "rms" ? ch.rms.slice() : ch.max.map((x, i) => Math.max(Math.abs(x), Math.abs(ch.min[i])));
    v.sort((a, b) => a - b);
    m[k] = v[Math.min(v.length - 1, Math.floor(v.length * 0.999))] || 1;
  }
  return m[k];
}

function buildTracks() {
  tracks = [];
  for (const id of ["rvImuTracks", "rvEmgTracks"]) $(id).innerHTML = "";
  const cs = D.imu ? calState() : null;          // (no spine-angle card in IMU Wireless: removed 2026-12-04)
  // IMU
  if (emgOnly) { /* hidden */ }
  else if (D.imu) {
    const names = Object.keys(D.imu.pods);
    for (const n of names) {
      const p = D.imu.pods[n], role = cs && cs.map[UP] === n ? UP : cs && cs.map[LO] === n ? LO : "";
      if (imuMode === "ang" && der.pods[n]) {
        seriesTrack($("rvImuTracks"), n, `${role ? role + " · " : ""}${der.pods[n].ref}`, (k) => der.pods[n].ang[k], "°", (v) => isFinite(v) ? v.toFixed(1) + "°" : "—", 10);
      } else if (imuMode !== "ang" && p[imuMode]) {
        const sc = imuMode === "gyr" ? RAD2DEG : 1, unit = imuMode === "gyr" ? "°/s" : "m/s²";
        const cols = [0, 1, 2].map((k) => p[imuMode].map((r) => r[k] * sc));
        seriesTrack($("rvImuTracks"), n, `${role ? role + " · " : ""}${imuMode === "acc" ? "x y z (incl. gravity)" : "x y z"}`, (k) => cols[k], unit,
          (v) => isFinite(v) ? v.toFixed(imuMode === "gyr" ? 0 : 2) : "—", imuMode === "gyr" ? 30 : 2);
      }
    }
    axisTrack($("rvImuTracks"));
    $("rvImuHint").textContent = imuMode === "ang" ? "flexion / lat. bend / axial rot. (X-Y-Z)" : `${D.imu.t.length.toLocaleString()} frames · ${D.imu.clock === "daq" ? "DAQ clock" : D.imu.clock === "pc" ? "aligned by PC clock" : "board clock"}`;
  } else $("rvImuTracks").innerHTML = `<div class="emgempty">No IMU data in this recording.</div>`;
  // EMG (Delsys Trigno, emg.json): the card shows only for trials that recorded EMG
  $("rvEmgCard").classList.toggle("hidden", !(D.emg && D.emg.channels.length));
  if (D.emg && D.emg.channels.length) {
    const gmax = {
      raw: Math.max(...D.emg.channels.map((c) => chanMax(c, "raw"))),
      rms: Math.max(...D.emg.channels.map((c) => chanMax(c, "rms"))),
    };
    for (const ch of D.emg.channels) emgTrack($("rvEmgTracks"), ch, gmax);
    axisTrack($("rvEmgTracks"));
    const hasNorm = D.emg.channels.some((c) => c.ref_mv);
    $("rvEmgNorm").disabled = !hasNorm;
    $("rvEmgNorm").title = hasNorm ? `RMS as % of the MVC / RVC (${D.emg.norm_source}, saved ${D.emg.norm_saved})` : "No MVC / RVC reference for this participant: record one in step 5 · MVC / RVC";
    $("rvEmgHint").textContent = `${D.emg.file} · ${D.emg.rate_hz} Hz · mean removed, no filter · ${+(D.emg.bin_s * 1000).toFixed(1)} ms bins · RMS 100 ms · time: ${D.emg.t0_src}` + (emgMode === "norm" && hasNorm ? " · % of " + D.emg.norm_source : "");
  } else { $("rvEmgTracks").innerHTML = `<div class="emgempty">No EMG (DAQ) data in this recording.</div>`; $("rvEmgHint").textContent = ""; }
  drawAll();
}

// ---------------- drawing ----------------
window.addEventListener("themechange", () => drawAll()); // canvases read the colour tokens when drawn
function drawAll() {
  for (const t of tracks) {
    const c = t.cv, dpr = window.devicePixelRatio || 1, W = c.clientWidth, H = c.clientHeight;
    if (!W || !H) continue;
    if (c.width !== Math.round(W * dpr) || c.height !== Math.round(H * dpr)) { c.width = Math.round(W * dpr); c.height = Math.round(H * dpr); }
    const g = c.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
    t.draw(g, W, H);
  }
  drawOverview();
  placeCursor();
}

function drawOverview() {
  const c = $("rvOvCv"), dpr = window.devicePixelRatio || 1, W = c.clientWidth, H = c.clientHeight;
  if (!W) return;
  if (c.width !== Math.round(W * dpr)) { c.width = Math.round(W * dpr); c.height = Math.round(H * dpr); }
  const g = c.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, W, H);
  const X = (t) => ((t - full[0]) / (full[1] - full[0])) * W;
  // summed EMG RMS as a quick activity trace
  if (D.emg && D.emg.channels.length) {
    const n = D.emg.channels[0].rms.length, step = Math.max(1, Math.floor(n / W)), sum = [];
    for (let i = 0; i < n; i += step) sum.push([i, D.emg.channels.reduce((a, ch) => a + ch.rms[i], 0)]);
    const m = Math.max(...sum.map((s) => s[1])) || 1;
    g.fillStyle = css("--border-strong"); g.beginPath(); g.moveTo(0, H);
    for (const [i, v] of sum) g.lineTo(X(D.emg.t0 + i * D.emg.bin_s), H - (v / m) * (H - 4));
    g.lineTo(W, H); g.fill();
  }
  for (const e of D.events || []) {
    if (e.type !== "marker" || e.t == null) continue;
    g.fillStyle = css("--accent"); g.fillRect(X(e.t) - 1, 0, 2, H);
  }
  const w = $("rvOvWin");
  w.style.left = `${(X(view[0]) / W) * 100}%`; w.style.width = `${((X(view[1]) - X(view[0])) / W) * 100}%`;
  w.classList.toggle("hidden", view[0] <= full[0] && view[1] >= full[1]);
}

function placeCursor() {
  for (const t of tracks) {
    const W = t.cv.clientWidth, x = ((cur - view[0]) / (view[1] - view[0])) * W;
    t.curEl.style.transform = `translateX(${x.toFixed(1)}px)`;
    t.curEl.style.display = cur >= view[0] && cur <= view[1] ? "" : "none";
    t.val.textContent = t.value(cur);
  }
  $("rvOvCur").style.left = `${((cur - full[0]) / (full[1] - full[0])) * 100}%`;
  $("rvTime").textContent = `${(cur - full[0]).toFixed(3)} s`;
  updateSpine();
  syncVideo(false);
}

// ---------------- GoPro video, kept in step with the cursor ----------------
// Every camera of the trial in one row. offset = IMU time (s, as D.imu.t) at video time 0, per camera; long videos
// come in chapters played one after the other. The offset controls act on the selected camera (menu or click).
let VCS = [];                                    // [{cam, el, vid, msg, time, idx, dur: [s per chapter], off, fps, err}]
let VC = null;                                   // the selected one
function camFps(c) {
  const f = parseFloat((c.settings || {})["Frame rate"]);
  return f > 0 ? f : 60;
}
function eachVid(fn) { for (const v of VCS) fn(v); }
function setupVideo() {
  const v = D.video, card = $("rvVideoCard"), row = $("rvVidRow");
  eachVid((x) => { x.vid.pause(); x.vid.removeAttribute("src"); x.vid.load(); });
  VCS = []; VC = null; row.innerHTML = "";
  if (!v || !v.cams.length) { card.classList.add("hidden"); return; }
  card.classList.remove("hidden");
  row.style.setProperty("--n", v.cams.length);
  row.classList.toggle("n1", v.cams.length === 1);
  for (const c of v.cams) {
    const el = document.createElement("div");
    el.className = "rv-vidtile";
    el.innerHTML = `<div class="rv-vidstage"><video preload="metadata" muted playsinline></video><div class="rv-vidmsg"></div>`
      + `<span class="rv-vidlabel"></span></div><div class="rv-vidtime mono">—</div>`;
    el.querySelector(".rv-vidlabel").textContent = c.name;
    el.title = [c.name, c.model, c.settings ? Object.values(c.settings).join(" · ") : ""].filter(Boolean).join(" · ");
    row.appendChild(el);
    const x = { cam: c, el, vid: el.querySelector("video"), msg: el.querySelector(".rv-vidmsg"), time: el.querySelector(".rv-vidtime"),
      idx: -1, dur: c.files.map(() => null), off: c.offset_s, fps: camFps(c), err: "" };
    x.vid.playbackRate = speed;
    el.onclick = () => selectCam(c.name, true);
    VCS.push(x);
    if (c.files.length) showChapter(x, 0);
    else x.msg.textContent = c.error ? `Not copied: ${c.error}. The video should still be on the camera's SD card.`
      : "On the camera's SD card: connect the camera (Settings in the recorder) and press Fetch video.";
  }
  const models = [...new Set(v.cams.map((c) => [c.model, c.settings ? Object.values(c.settings).join(" · ") : ""].filter(Boolean).join(" · ")))];
  $("rvVidHint").textContent = models.length === 1 ? models[0] : `${v.cams.length} cameras`;
  const sel = $("rvVidCam"), want = LS.get("vidCam", v.cams[0].name);
  sel.innerHTML = v.cams.map((c) => `<option value="${c.name}">${c.name}</option>`).join("");
  sel.closest("label").classList.toggle("hidden", v.cams.length < 2);
  $("rvVidFetch").classList.toggle("hidden", v.cams.every((c) => c.files.length));
  selectCam(v.cams.some((c) => c.name === want) ? want : v.cams[0].name, false);
  syncVideo(true);
}
$("rvVidCam").onchange = () => selectCam($("rvVidCam").value, true);
function selectCam(name, remember) {
  VC = VCS.find((x) => x.cam.name === name) || VCS[0];
  if (remember) LS.set("vidCam", VC.cam.name);
  $("rvVidCam").value = VC.cam.name;
  eachVid((x) => x.el.classList.toggle("on", x === VC));
  const c = VC.cam, has = c.files.length > 0;
  $("rvVidOff").value = VC.off.toFixed(3);
  $("rvVidSrc").textContent = (VCS.length > 1 ? c.name + " offset: " : "Offset: ") + c.offset_src
    + (c.window_s ? `. Timestamp window: ${c.window_s[0].toFixed(3)} … ${c.window_s[1].toFixed(3)} s.` : ".")
    + " Tap an IMU in view of the cameras for a frame-exact offset, then match the tap here or with tools/gopro_sync.py.";
  for (const id of ["rvVidOff", "rvVidMinus", "rvVidPlus", "rvVidSave", "rvVidReset"]) $(id).disabled = !has;
}
function showChapter(x, i) {
  if (x.idx === i) return;
  x.idx = i; x.err = "";
  const f = x.cam.files[i];
  x.h264 = !!f.h264;                               // the H.264 copy when there is one (video/h264/)
  if (!f.h264 && f.codec === "hevc") {             // never hand the browser a HEVC file: wait for the H.264 copy
    x.err = "codec"; x.vid.removeAttribute("src"); x.vid.load();
    makeH264(x);
    return;
  }
  x.vid.src = f.h264 || f.url;
  x.vid.onloadedmetadata = () => {
    x.dur[i] = x.vid.duration;
    if (!x.vid.videoWidth) return noCodec(x);        // sound only: the browser has no decoder for the picture
    x.vid.playbackRate = speed;
    syncOne(x, true);
  };
  x.vid.onerror = () => noCodec(x, x.vid.error && x.vid.error.code !== 4 ? x.vid.error.message || "read error" : "");
}
function noCodec(x, why) {                         // e.g. HEVC (H.265) in a browser without HEVC decoding
  x.err = why || "codec";
  x.vid.pause();
  if (why) { x.msg.textContent = `The video could not be read: ${why}.`; return; }
  if (x.h264) {                                    // not even the H.264 copy plays
    x.msg.textContent = "This browser cannot play the video, not even its H.264 copy. The files are in the trial's video folder.";
    return;
  }
  makeH264(x);
}
// The camera's file is HEVC (or the browser cannot decode it): the server makes H.264 copies of the camera's chapters
// (video/h264/, ffmpeg), the tile shows the progress and plays the copies when they are ready.
async function makeH264(x) {
  if (x.conv) return;
  x.conv = true;
  const rel = D.meta.rel, names = x.cam.files.map((f) => f.file);
  const gone = () => !D || D.meta.rel !== rel || !VCS.includes(x);      // another recording was opened meanwhile
  x.msg.textContent = "The camera's video is HEVC. Making an H.264 copy for the player…";
  try {
    for (;;) {
      const r = await (await fetch("/api/video/h264", { method: "POST", headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ rel, files: names }) })).json();
      if (gone()) return;
      if (!r.ok) throw new Error(r.error || "the server refused");
      const st = names.map((n) => r.files[n] || { state: "error", error: "no answer" });
      const bad = st.find((s) => s.state === "error");
      if (bad) throw new Error(bad.error);
      if (st.every((s) => s.state === "done")) {
        x.cam.files.forEach((f, i) => { f.h264 = st[i].url; });
        x.msg.textContent = "";
        x.idx = -1; x.err = "";
        showChapter(x, 0);
        return;
      }
      const pct = Math.round(st.reduce((a, s) => a + (s.state === "done" ? 100 : s.pct || 0), 0) / st.length);
      x.msg.textContent = st.some((s) => s.state === "installing")
        ? "The camera's video is HEVC. Installing the converter (ffmpeg), once…"
        : `The camera's video is HEVC. Making an H.264 copy for the player… ${pct} %`;
      await new Promise((ok) => setTimeout(ok, 700));
    }
  } catch (e) {
    if (!gone()) x.msg.textContent = `The H.264 copy for the player could not be made: ${e.message}. `
      + "The camera's file is in the trial's video folder and plays in a desktop player.";
  } finally { x.conv = false; }
}
function vidTarget(x, t) {                       // IMU time -> [chapter, video time in it] or null outside the video
  let vt = t - x.off;
  if (vt < 0) return null;
  for (let i = 0; i < x.dur.length; i++) {
    const d = x.dur[i];
    if (d == null || vt < d) return [i, vt];
    vt -= d;
  }
  return null;
}
function syncVideo(force) { eachVid((x) => syncOne(x, force)); }
function syncOne(x, force) {
  const vid = x.vid;
  if (!x.cam.files.length || x.err) return;
  const tg = vidTarget(x, cur);
  const total = x.dur.every((d) => d != null) ? x.dur.reduce((a, b) => a + b, 0) : null;
  if (!tg) {
    vid.pause();
    x.msg.textContent = cur < x.off ? "Before the video starts" : "After the video ends";
    x.time.textContent = total != null ? `video ends at IMU ${(x.off + total).toFixed(3)} s` : "—";
    return;
  }
  x.msg.textContent = "";
  if (tg[0] !== x.idx) { showChapter(x, tg[0]); return; }
  if (!(vid.readyState >= 1)) return;
  const vt = Math.min(tg[1], (vid.duration || tg[1]) - 1e-3);
  const all = x.dur.slice(0, tg[0]).reduce((a, b) => a + (b || 0), 0) + vt;
  x.time.textContent = `${x.cam.name} · ${all.toFixed(3)} s · frame ${Math.floor(all * x.fps + 1e-6)}` + (total ? ` / ${total.toFixed(1)} s` : "");
  if (playing) {
    vid.playbackRate = speed;
    if (vid.paused) vid.play().catch(() => {});
    if (Math.abs(vid.currentTime - vt) > 0.12) vid.currentTime = vt;
  } else {
    if (!vid.paused) vid.pause();
    if (force || Math.abs(vid.currentTime - vt) > 0.5 / x.fps) vid.currentTime = vt;
  }
}
function pauseVideos() { eachVid((x) => x.vid.pause()); syncVideo(true); }
function setOffset(v) { if (!VC) return; VC.off = v; $("rvVidOff").value = v.toFixed(3); syncOne(VC, true); }
$("rvVidOff").onchange = () => { const v = parseFloat($("rvVidOff").value); if (isFinite(v)) setOffset(v); };
$("rvVidMinus").onclick = () => VC && setOffset(VC.off - 1 / VC.fps);
$("rvVidPlus").onclick = () => VC && setOffset(VC.off + 1 / VC.fps);
async function postOffset(off) {
  const r = await (await fetch("/api/video/offset", { method: "POST", headers: { "Content-Type": "application/json" },
    body: JSON.stringify({ rel: D.meta.rel, cam: VC.cam.name, offset_s: off }) })).json().catch(() => ({ ok: false }));
  if (!r.ok) { toast(r.error || "Could not save the offset", true); return false; }
  return true;
}
$("rvVidSave").onclick = async () => { if (VC && await postOffset(VC.off)) { toast(`${VC.cam.name}: offset ${VC.off.toFixed(3)} s saved (video/sync.json)`); openRec(D.meta.rel); } };
$("rvVidReset").onclick = async () => { if (VC && await postOffset(null)) openRec(D.meta.rel); };
$("rvVidFetch").onclick = () => fetchVideo(D.meta.rel, $("rvVidFetch"));

// ---------------- spine replay ----------------
function updateSpine() {
  if (!D || !D.imu || emgOnly) { if (spine) spine.pose(null, null); return; }
  const cs = calState();
  const gate = !cs.live;
  $("rvStage").classList.toggle("uncal", gate);
  $("rvGate").classList.toggle("hidden", !gate);
  $("rvCalSrc").textContent = D.cal ? D.cal.source : "no calibration found";
  if (gate) {
    $("rvGateTitle").textContent = !cs.q0ok ? "No static calibration for this recording" : "No forward-bend axis in this recording";
    $("rvGateText").textContent = !cs.q0ok
      ? "Neither spine_cal.json nor calibration.json has neutral orientations for both IMUs, so the spine cannot be posed."
      : "The neutral posture is known, but the body's left–right axis was not saved: flexion, side bend and rotation would be mixed.";
    $("rvGateAnyway").classList.toggle("hidden", !cs.q0ok);
    if (spine) spine.pose(null, null);
    angleBox(null);
    return;
  }
  const i = idxAt(D.imu.t, cur), B = cs.B || [1, 0, 0, 0];
  if (spine) spine.setAxesFrame(D.cal.q0, cs.B);
  const segAt = (n, k) => (n && D.imu.pods[n] && D.cal.q0[n] ? segment(D.imu.pods[n].q[k], D.cal.q0[n], B) : null);
  const seg = (n) => segAt(n, i);
  const segQ = Object.fromEntries(SENSOR_SEGS.map((s) => [s, seg(cs.map[s])]));
  const a = segQ[UP], b = segQ[LO];
  // IMU trails: each sensor's path over the TRAIL_S seconds of the recording before the cursor (at most 120 poses)
  let hist = null;
  if (a && b && $("rvTrails").checked) {
    const i0 = idxAt(D.imu.t, cur - TRAIL_S), step = Math.max(1, Math.ceil((i - i0) / 120));
    hist = [];
    for (let k = i0; k < i; k += step) hist.push(Object.fromEntries(SENSOR_SEGS.map((s) => [s, segAt(cs.map[s], k)])));
  }
  if (spine) spine.pose(a && b ? segQ : null, 0.7, hist);
  angleBox(anglesAt(cs, i));
}
// key angles at frame i: joint matrix (each region's upper sensor relative to its lower one) + kyphosis / lordosis
function anglesAt(cs, i) {
  const qa = Object.fromEntries(Object.entries(D.imu.pods).map(([n, p]) => [n, p.q ? p.q[i] : null]));
  return spineAngles(ANGLES, qa, { q0: D.cal.q0, B: cs.B, align: D.cal.align }, cs.map);
}
const f1 = (v) => (v != null && isFinite(v) ? v.toFixed(1) + "°" : "—");
function angleBox(r) {
  const el = $("rvAngles"), J = ANGLES.joints || [];
  if (el.dataset.layout !== BRACE_KEY()) {
    el.dataset.layout = BRACE_KEY();
    el.innerHTML = `<table class="rv-jt"><thead><tr><th></th><th class="flex">Flexion</th><th class="lat">Lat. bend</th><th class="axi">Axial rot.</th></tr></thead><tbody>`
      + J.map((j) => `<tr data-k="${j.key}"><th>${j.label}<small>${j.up}–${j.lo}</small></th><td></td><td></td><td></td></tr>`).join("")
      + `</tbody></table><div class="rv-curves">`
      + [["kyph", "Kyphosis", ANGLES.kyphosis], ["lord", "Lordosis", ANGLES.lordosis]].map(([c, n, d]) =>
        `<div class="a ${c}"><b>—</b><small>${n}${d ? ` · ${d.up}–${d.lo}` : " · not defined for this layout"}</small></div>`).join("") + `</div>`;
  }
  for (const tr of el.querySelectorAll("tbody tr")) {
    const v = r && r.joints[tr.dataset.k];
    [...tr.querySelectorAll("td")].forEach((td, k) => { td.textContent = f1(v && v[k]); });
  }
  const tiles = el.querySelectorAll(".rv-curves .a");
  tiles[0].firstChild.textContent = f1(r && r.kyphosis);
  tiles[1].firstChild.textContent = f1(r && r.lordosis);
  for (const t of tiles) t.classList.toggle("delta", !!r && !r.absolute);
  $("rvAngCap").textContent = !r ? "Needs the still hold and forward bend (spine_cal.json) of this recording."
    : "Joint angles: upper sensor relative to lower, 0 in the still hold; flexion +forward, lateral bend +left, axial rotation +left. "
      + (r.absolute ? "Kyphosis / lordosis: sagittal angle between the two sensors' surfaces, standing curvature included (jig-aligned IMUs); + = kyphotic / lordotic."
        : "Kyphosis / lordosis shown as change from the still hold (Δ): this recording has no jig alignment, so the standing curvature is unknown.");
}
const BRACE_KEY = () => (ANGLES.joints || []).map((j) => j.key).join(",");
// all frames -> CSV in the browser's downloads
function anglesCsv() {
  if (!D || !D.imu) return;
  const cs = calState();
  if (!cs.live) { toast("No spine calibration for this recording: nothing to export", true); return; }
  const J = ANGLES.joints || [], ax = ["flex", "lat", "axial"];
  // curvature columns: kyphosis_deg / lordosis_deg (standing curvature included) or *_delta_deg (change from the still hold)
  const d = !(D.cal.align && cs.B) ? "_delta" : "";
  const head = ["t_s", "frame", ...J.flatMap((j) => ax.map((a) => `${j.key}_${j.up}_${j.lo}_${a}_deg`)), `kyphosis${d}_deg`, `lordosis${d}_deg`];
  const rows = [head.join(",")];
  for (let i = 0; i < D.imu.t.length; i++) {
    const r = anglesAt(cs, i);
    const v = (x) => (x != null && isFinite(x) ? x.toFixed(3) : "");
    rows.push([D.imu.t[i].toFixed(5), D.imu.frame[i], ...J.flatMap((j) => [0, 1, 2].map((k) => v(r.joints[j.key] && r.joints[j.key][k]))), v(r.kyphosis), v(r.lordosis)].join(","));
  }
  if (D.imu.step > 1) toast(`Long recording: the CSV has every ${D.imu.step}th frame (as shown on this page)`);
  const a = document.createElement("a");
  a.href = URL.createObjectURL(new Blob([rows.join("\n") + "\n"], { type: "text/csv" }));
  a.download = `${(D.meta.rel || "trial").split(/[\\/]/).pop()}_spine_angles.csv`;
  a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 1000);
}
$("rvAngCsv").onclick = anglesCsv;

// ---------------- playback ----------------
let lastTs = 0;
function play() {
  if (!D) return;
  if (cur >= full[1] - 1e-3) cur = full[0];
  playing = true; lastTs = performance.now(); $("rvPlay").innerHTML = `<i class="ic ic-pause" aria-hidden="true"></i>`; $("rvPlay").setAttribute("aria-label", "Pause"); $("rvPlay").classList.add("on");
  requestAnimationFrame(tick);
}
function pause() { playing = false; $("rvPlay").innerHTML = `<i class="ic ic-play" aria-hidden="true"></i>`; $("rvPlay").setAttribute("aria-label", "Play"); $("rvPlay").classList.remove("on"); pauseVideos(); }
function tick(ts) {
  if (!playing) return;
  cur += ((ts - lastTs) / 1000) * speed; lastTs = ts;
  if (cur >= full[1]) { cur = full[1]; pause(); }
  if (cur > view[1] || cur < view[0]) {         // keep the cursor in the window
    const w = view[1] - view[0];
    view = clampView([cur - w * 0.1, cur + w * 0.9]); drawAll();
  } else placeCursor();
  if (playing) requestAnimationFrame(tick);
}
function seek(t) { cur = Math.max(full[0], Math.min(full[1], t)); placeCursor(); drawOverview(); }
function update(redraw) { if (redraw) drawAll(); else placeCursor(); }

function clampView(v) {
  const span = Math.min(full[1] - full[0], Math.max(0.05, v[1] - v[0]));
  let a = v[0];
  a = Math.max(full[0], Math.min(full[1] - span, a));
  return [a, a + span];
}

// ---------------- interaction ----------------
function plotTime(ev, cv) {
  const r = cv.getBoundingClientRect();
  return view[0] + ((ev.clientX - r.left) / r.width) * (view[1] - view[0]);
}
$("rvPlots").addEventListener("wheel", (ev) => {
  const cv = ev.target.closest(".rv-cvwrap")?.querySelector("canvas"); if (!cv || !D) return;
  ev.preventDefault();
  const t = plotTime(ev, cv), f = Math.pow(1.0015, ev.deltaY);
  view = clampView([t - (t - view[0]) * f, t + (view[1] - t) * f]); drawAll();
}, { passive: false });
$("rvPlots").addEventListener("pointerdown", (ev) => {
  const wrap = ev.target.closest(".rv-cvwrap"); if (!wrap || !D || ev.button !== 0) return;
  const cv = wrap.querySelector("canvas"), x0 = ev.clientX, v0 = view.slice(), W = cv.getBoundingClientRect().width;
  let moved = false;
  wrap.setPointerCapture(ev.pointerId);
  const mv = (e) => {
    if (Math.abs(e.clientX - x0) > 3) moved = true;
    if (!moved) return;
    const dt = ((e.clientX - x0) / W) * (v0[1] - v0[0]);
    view = clampView([v0[0] - dt, v0[1] - dt]); drawAll();
  };
  const up = (e) => {
    wrap.removeEventListener("pointermove", mv); wrap.removeEventListener("pointerup", up);
    if (!moved) seek(plotTime(e, cv));
  };
  wrap.addEventListener("pointermove", mv); wrap.addEventListener("pointerup", up);
});
$("rvPlots").addEventListener("dblclick", (ev) => { if (ev.target.closest(".rv-cvwrap") && D) { view = full.slice(); drawAll(); } });
$("rvOverview").addEventListener("pointerdown", (ev) => {
  if (!D) return;
  const el = $("rvOverview"), r = el.getBoundingClientRect();
  const go = (e) => {
    const t = full[0] + ((e.clientX - r.left) / r.width) * (full[1] - full[0]);
    const w = view[1] - view[0];
    if (t < view[0] || t > view[1]) view = clampView([t - w / 2, t + w / 2]);
    seek(t); drawAll();
  };
  go(ev); el.setPointerCapture(ev.pointerId);
  el.onpointermove = (e) => { if (e.buttons) go(e); };
});
$("rvPlay").onclick = () => (playing ? pause() : play());
function seg(id, cur0, onSet) {
  const box = $(id);
  for (const b of box.querySelectorAll("button")) {
    b.classList.toggle("on", b.dataset.v === String(cur0));
    b.onclick = () => { for (const x of box.querySelectorAll("button")) x.classList.toggle("on", x === b); onSet(b.dataset.v); };
  }
}
seg("rvSpeed", 1, (v) => { speed = +v; eachVid((x) => { x.vid.playbackRate = speed; }); });
seg("rvImuMode", imuMode, (v) => { imuMode = v; LS.set("imuMode", v); if (D) buildTracks(); });
seg("rvEmgMode", emgMode, (v) => { emgMode = v; LS.set("emgMode", v); if (D) buildTracks(); });
seg("rvEmgScale", emgScale, (v) => { emgScale = v; LS.set("emgScale", v); if (D) buildTracks(); });
seg("rvView", "side", (v) => spine && spine.setView(v));
const TRAIL_S = 3;                               // seconds of path shown behind the cursor
$("rvTrails").checked = !!LS.get("trails", false);
$("rvTrails").onchange = () => { LS.set("trails", $("rvTrails").checked); updateSpine(); };
$("rvAxes").checked = !!LS.get("axes", true);
$("rvAxes").onchange = () => { LS.set("axes", $("rvAxes").checked); if (spine) spine.setAxes($("rvAxes").checked); };
$("rvGateAnyway").onclick = () => { anyway = true; derive(); buildTracks(); };
$("rvSearch").oninput = renderList;
$("rvShowCal").onchange = renderList;
$("rvRefresh").onclick = loadList;

document.addEventListener("keydown", (e) => {
  if (e.target.closest("input, select, textarea") || !D) return;
  const dt = D.imu && D.imu.t.length > 1 ? (D.imu.t[D.imu.t.length - 1] - D.imu.t[0]) / (D.imu.t.length - 1) : 0.01;
  if (e.code === "Space") { e.preventDefault(); playing ? pause() : play(); }
  else if (e.key === "ArrowRight") { e.preventDefault(); seek(cur + (e.shiftKey ? 1 : dt)); }
  else if (e.key === "ArrowLeft") { e.preventDefault(); seek(cur - (e.shiftKey ? 1 : dt)); }
  else if (e.key === "Home") { seek(full[0]); }
  else if (e.key === "End") { seek(full[1]); }
});
new ResizeObserver(() => D && drawAll()).observe($("rvPlots"));

// ---------------- start ----------------
spineReady = createSpine($("rvThree")).then((s) => { spine = s; s.setAxes($("rvAxes").checked); $("rvLoad3d").classList.add("hidden"); if (D) updateSpine(); })
  .catch((e) => { $("rvLoad3d").textContent = "3D view failed: " + e.message + (/webgl/i.test(e.message) ? ". The browser's graphics (GPU) process is off, usually after it crashed: restart the browser completely (Chrome: type chrome://restart in the address bar), then reload this page." : ""); });
try { TASKS = await (await fetch("/static/tasks.json", { cache: "no-store" })).json(); } catch { TASKS = []; }
await loadList();
watchBatch();
const want = new URLSearchParams(location.search).get("rel") || LS.get("last", "");
if (want && SESS.some((s) => s.rel === want)) openRec(want);

// ---------------- magnetometer comparison (mag_compare.json of a trial recorded with it on) ----------------
const MAG_COL = ["--c1", "--c2", "--c3", "--c4", "--c5", "--c6"];
async function loadMag(rel, my) {
  const card = $("rvMagCard");
  card.classList.add("hidden");
  let j;
  try { j = await (await fetch("/api/mag_compare?rel=" + encodeURIComponent(rel))).json(); } catch (e) { return; }
  if (my !== loadSeq || !j || !j.has) return;
  card.classList.remove("hidden");
  if (!j.result) { $("rvMagHint").textContent = j.error || "no result yet"; $("rvMagPairs").innerHTML = $("rvMagImus").innerHTML = ""; $("rvMagNote").textContent = ""; drawMag(null); return; }
  const R = j.result, f = (v, d = 1) => (v == null ? "—" : (+v).toFixed(d));
  const imus = Object.entries(R.imus);
  $("rvMagHint").textContent = `${imus.length} IMUs · ${imus.length ? f(imus[0][1].rate_hz, 0) : "?"} Hz · ${R.source.join(" + ")}`;
  $("rvMagPairs").innerHTML = `<tr><th>Pair</th><th title="Largest minus smallest disagreement during the trial">Disagreement range</th>` +
    `<th title="Root mean square about the first second">RMS</th><th title="Last second minus first second">End − start</th>` +
    `<th title="Change of the sensor-to-sensor orientation, first vs last second, game rotation vector">Return, game</th>` +
    `<th title="The same with the rotation vector (with magnetometer)">Return, magnetometer</th><th title="Both IMUs within ${R.still_deg}° of still in the first and the last second">Still at both ends</th></tr>` +
    R.pairs.map((p) => `<tr><td>${p.pair}</td><td>${f(p.range_deg)}°</td><td>${f(p.rms_deg)}°</td><td>${f(p.end_minus_start_deg)}°</td>` +
      `<td>${f(p.return.game_deg)}°</td><td>${f(p.return.rv_deg)}°</td><td>${p.return.still_start && p.return.still_end ? "yes" : "no"}</td></tr>`).join("");
  const low = (a) => (+a["0"] || 0) + (+a["1"] || 0);
  $("rvMagImus").innerHTML = `<tr><th>IMU</th><th title="Change of this IMU's own heading difference (magnetometer minus game) during the trial">Heading difference range</th>` +
    `<th>End − start</th><th title="Mean and range of the magnetic field strength at the sensor">Field µT</th>` +
    `<th title="Samples with magnetometer calibration status 0 or 1 (unreliable / low)">Low accuracy</th>` +
    `<th title="The BNO085's own heading accuracy estimate, median">Own estimate</th><th title="Largest tilt disagreement between the two quaternions (should be near 0)">Tilt mismatch</th></tr>` +
    imus.map(([n, v]) => `<tr><td>${n}</td><td>${f(v.range_deg)}°</td><td>${f(v.end_minus_start_deg)}°</td>` +
      `<td>${v.field_uT ? `${f(v.field_uT.mean, 0)} (${f(v.field_uT.min, 0)}–${f(v.field_uT.max, 0)})` : "—"}</td>` +
      `<td>${(100 * low(v.mag_accuracy) / Math.max(1, v.samples)).toFixed(0)}%</td><td>${v.rv_err_deg ? f(v.rv_err_deg.median) + "°" : "—"}</td>` +
      `<td>${f(v.tilt_mismatch_deg.max)}°</td></tr>`).join("");
  $("rvMagNote").textContent = `For scale, the BNO085 data sheet's nominal figures: rotation vector ${R.reference.rv_static_deg}° static / ` +
    `${R.reference.rv_dynamic_deg}° dynamic rotation error; game rotation vector heading drift ${R.reference.game_heading_drift_deg_per_min}°/min. ` +
    `Files in the trial folder: mag.csv, mag_compare.json.`;
  drawMag(R);
}
function drawMag(R) {
  const c = $("rvMagPlot"), dpr = Math.min(2, window.devicePixelRatio || 1), w = c.clientWidth, h = c.clientHeight;
  if (!w || !h) return;
  c.width = Math.round(w * dpr); c.height = Math.round(h * dpr);
  const g = c.getContext("2d"); g.scale(dpr, dpr); g.clearRect(0, 0, w, h);
  const css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
  const S = R ? Object.entries(R.series.dd) : [];
  if (!S.length) return;
  let lo = -1, hi = 1, t1 = 1;
  for (const [, s] of S) { for (const v of s.deg) { lo = Math.min(lo, v); hi = Math.max(hi, v); } t1 = Math.max(t1, s.t[s.t.length - 1]); }
  const padL = 40, padB = 18, padT = 16, X = (t) => padL + (w - padL - 8) * t / t1, Y = (v) => padT + (h - padT - padB) * (hi - v) / (hi - lo);
  g.font = "11px ui-monospace, Consolas, monospace"; g.fillStyle = css("--text-3") || "#888"; g.strokeStyle = css("--border") || "#ccc"; g.lineWidth = 1;
  for (const v of [lo, 0, hi]) { g.beginPath(); g.moveTo(padL, Y(v)); g.lineTo(w - 8, Y(v)); g.stroke(); g.fillText(v.toFixed(1) + "°", 2, Y(v) + 4); }
  g.fillText("0 s", padL, h - 4); g.fillText(t1.toFixed(0) + " s", w - 40, h - 4);
  const fallback = ["#e4572e", "#17bebb", "#ffc914", "#76b041", "#7d5ba6", "#2e86ab"];
  S.forEach(([name, s], k) => {
    const col = css(MAG_COL[k % 6]) || fallback[k % 6];
    g.strokeStyle = col; g.lineWidth = 1.5; g.beginPath();
    s.t.forEach((t, i) => (i ? g.lineTo(X(t), Y(s.deg[i])) : g.moveTo(X(t), Y(s.deg[i])))); g.stroke();
    g.fillStyle = col; g.fillText(name, padL + 8 + k * 70, 11);
  });
}
window.addEventListener("resize", () => { if (!$("rvMagCard").classList.contains("hidden")) loadMag(LS.get("last", ""), loadSeq); });
