// IMU Wireless main page, laid out like the IMU DAQ GUI (host/static/index.html + workflow.js):
//   1 Connect & check · 2 Session · 3 Participant · 4 MVC / RVC (EMG only, mvc.js) · 5 Calibration (per participant:
//   a jig alignment, b still hold, c forward bend) · 6 Task recording · 7 Review (own page). The six-face sensor
//   calibration view stays in index.html but is hidden (not in VIEWS / flownav.js).
// Live data: /api/stream (one connection shared by all tabs, stream.js). Rows: [t_us, "F", frame, then per IMU
// ok, fresh, w, x, y, z]; while the board streams accelerometer + gyroscope (recordings) each row then has per IMU
// ax ay az [m/s^2] gx gy gz [rad/s]. "s" = server status, "log" = new log lines.
(function () {
  "use strict";
  const $ = (id) => document.getElementById(id);
  const D = 180 / Math.PI;
  const LS = {
    get(k, d) { try { const v = localStorage.getItem("wl." + k); return v == null ? d : JSON.parse(v); } catch { return d; } },
    set(k, v) { try { localStorage.setItem("wl." + k, JSON.stringify(v)); } catch { /* private mode */ } },
  };
  const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  const css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
  let S = null;                                   // last server status
  let names = [];                                 // IMU names (board order)
  const VIEWS = ["connect", "session", "cal", "record", "mvc"];   // "participant" was merged into "session"   // "sensorcal" hidden (flownav.js)
  let ROUTE = "connect";
  // Settings > IMU recording > Record IMU off: trials record EMG / video only. The board is then not connected, and
  // every part that only serves the IMU set is hidden (body.imu-off, app.css .imu-only / .imuoff-only).
  const imuOff = () => !!(S && S.settings && S.settings.record_imu === false);
  const emgWanted = () => !!(S && S.emg && S.emg.cfg && S.emg.cfg.enabled);
  const videoWanted = () => !!(S && S.gopro && S.gopro.cfg && S.gopro.cfg.enabled);
  const offKinds = () => [emgWanted() ? "EMG" : "", videoWanted() ? "video" : ""].filter(Boolean).join(" + ");

  // ---------------- quaternions ----------------
  const qmul = (a, b) => [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
  const qconj = (q) => [q[0], -q[1], -q[2], -q[3]];
  const qnorm = (q) => { const n = Math.hypot(...q) || 1; return q.map((v) => v / n); };
  const qpos = (q) => (q[0] < 0 ? q.map((v) => -v) : q);
  function qmean(list) {                          // sign-aligned average, fine for clustered samples
    const r = list[0], acc = [0, 0, 0, 0];
    for (const q of list) { const s = q[0] * r[0] + q[1] * r[1] + q[2] * r[2] + q[3] * r[3] < 0 ? -1 : 1; for (let i = 0; i < 4; i++) acc[i] += s * q[i]; }
    return qpos(qnorm(acc));
  }
  function rotvec(q) {                            // rotation vector (axis * angle, rad)
    q = qpos(q);
    const s = Math.hypot(q[1], q[2], q[3]);
    if (s < 1e-9) return [0, 0, 0];
    const th = 2 * Math.atan2(s, q[0]);
    return [q[1] / s * th, q[2] / s * th, q[3] / s * th];
  }
  function qFromAxes(X, Y, Z) {                   // rotation whose matrix columns are X, Y, Z
    const m00 = X[0], m10 = X[1], m20 = X[2], m01 = Y[0], m11 = Y[1], m21 = Y[2], m02 = Z[0], m12 = Z[1], m22 = Z[2];
    const tr = m00 + m11 + m22;
    let w, x, y, z;
    if (tr > 0) { const s = Math.sqrt(tr + 1) * 2; w = s / 4; x = (m21 - m12) / s; y = (m02 - m20) / s; z = (m10 - m01) / s; }
    else if (m00 > m11 && m00 > m22) { const s = Math.sqrt(1 + m00 - m11 - m22) * 2; w = (m21 - m12) / s; x = s / 4; y = (m01 + m10) / s; z = (m02 + m20) / s; }
    else if (m11 > m22) { const s = Math.sqrt(1 + m11 - m00 - m22) * 2; w = (m02 - m20) / s; x = (m01 + m10) / s; y = s / 4; z = (m12 + m21) / s; }
    else { const s = Math.sqrt(1 + m22 - m00 - m11) * 2; w = (m10 - m01) / s; x = (m02 + m20) / s; y = (m12 + m21) / s; z = s / 4; }
    return qnorm([w, x, y, z]);
  }
  function rpy(q) {                               // ZYX: roll x, pitch y, yaw z (deg)
    const [w, x, y, z] = q;
    return [Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) * D,
      Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x)))) * D,
      Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) * D];
  }
  const rot = (q, v) => { const p = qmul(qmul(q, [0, v[0], v[1], v[2]]), qconj(q)); return [p[1], p[2], p[3]]; };
  const upInSensor = (q) => rot(qconj(q), [0, 0, 1]);        // world "up" in sensor axes
  const angDeg = (a, b) => Math.acos(Math.max(-1, Math.min(1, a[0] * b[0] + a[1] * b[1] + a[2] * b[2]))) * D;

  // ---------------- toasts (IMU DAQ style) ----------------
  function toast(text, bad) {
    if (bad === "ok") bad = false;
    const el = document.createElement("div");
    el.className = "tst" + (bad ? " bad" : "");
    el.innerHTML = `<span class="ti">${bad ? "!" : '<i class="ic ic-check" aria-hidden="true"></i>'}</span><span class="tm"></span><span></span><button class="tx">×</button>`;
    el.querySelector(".tm").textContent = text;
    el.querySelector(".tx").onclick = () => el.remove();
    $("toasts").appendChild(el);
    setTimeout(() => el.remove(), bad ? 8000 : 4000);
  }
  async function api(path, body) {
    const r = await fetch(path, body === undefined ? { cache: "no-store" } :
      { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
    const j = await r.json().catch(() => ({ ok: false, error: `HTTP ${r.status}` }));
    if (j.ok === false) throw new Error(j.error || "failed");
    return j;
  }
  const tryApi = (p, b) => api(p, b).catch((e) => { toast(e.message, true); return null; });

  // ---------------- routes, slots, folds ----------------
  function route() {
    let r = location.hash.slice(1);
    if (r.startsWith("cal-")) r = "cal";
    if (r === "participant") {                     // merged into step 2: show its part of the page
      r = "session";
      setTimeout(() => { const el = $("participant"); if (el) el.scrollIntoView({ block: "start" }); }, 0);
    }
    if (!VIEWS.includes(r)) r = S && S.link && S.link.connected ? "record" : "connect";
    ROUTE = r;
    document.body.dataset.route = r;
    for (const v of document.querySelectorAll(".view")) v.classList.toggle("on", v.dataset.view === r);
    const view = document.querySelector(`.view[data-view="${r}"]`);
    // move the live sections into this page's slots (each one goes to the first slot of its kind)
    const parts = { tiles: $("statusRow"), imu: $("foldImu"), emg: $("foldEmg"), log: $("foldLog") };
    for (const [k, el] of Object.entries(parts)) {
      const slot = view.querySelector(`.slot[data-slot="${k}"]`);
      (slot || $("parking")).appendChild(el);
    }
    for (const f of view.querySelectorAll("iframe[data-src]")) if (!f.src) f.src = f.dataset.src;
    if (window.FlowNav) { FlowNav.current = r; FlowNav.redraw && FlowNav.redraw(); }
    setTimeout(() => window.dispatchEvent(new Event("resize")), 0);   // canvases: each page sizes the traces its own way
    if (r === "connect") pollBoards();
    if (r === "record") refreshTrial();
    if (r === "cal") jigRefOptions();
    spineApply();
    sizeCanvases();
    window.scrollTo(0, 0);
  }
  window.addEventListener("hashchange", route);
  for (const f of document.querySelectorAll(".fold")) {
    const h = f.querySelector(".foldhead");
    const key = "fold." + f.dataset.fold;
    f.classList.toggle("open", LS.get(key, true));
    h.addEventListener("click", (e) => {
      if (e.target.closest(".foldtools")) return;
      f.classList.toggle("open"); LS.set(key, f.classList.contains("open")); sizeCanvases();
    });
    h.addEventListener("keydown", (e) => { if (e.key === "Enter") h.click(); });
  }
  for (const t of document.querySelectorAll(".stile[data-go]")) t.onclick = () => {
    const g = t.dataset.go;
    if (g === "drawerEmg") { openDrawer(true); setTimeout(() => $("emgCard").scrollIntoView({ behavior: "smooth", block: "start" }), 150); return; }
    if (g === "drawerGopro") { openDrawer(true); setTimeout(() => $("goproCard").scrollIntoView({ behavior: "smooth", block: "start" }), 150); return; }
    if (VIEWS.includes(g)) location.hash = g;
    else { const el = $(g); if (el) { el.classList.add("open"); el.scrollIntoView({ behavior: "smooth", block: "start" }); } }
  };
  const markFlow = (k, on) => window.FlowNav && FlowNav.mark(k, on);
  window.FlowMark = (k, on) => markFlow(k, on);

  // ---------------- date / subject / task ----------------
  const today = () => { const d = new Date(); return new Date(d - d.getTimezoneOffset() * 60000).toISOString().slice(0, 10); };
  $("date").value = LS.get("date", today());
  $("subject").value = LS.get("subject", "sub01");
  const who = () => ({ date: $("date").value || today(), subject: ($("subject").value || "").trim() || "sub01" });
  const dateId = (d) => d.replace(/-/g, "").slice(2);
  let TASKS = [];
  function taskKey() { return $("taskSel").value || "task"; }
  function updateWho() {
    const w = who();
    LS.set("date", w.date); LS.set("subject", w.subject);
    $("piWho").textContent = `${w.date} · ${w.subject}`;
    if (document.activeElement !== $("pi_subject")) $("pi_subject").value = w.subject;
    const tr = String($("trial").value || 1).padStart(2, "0");
    $("takePath").textContent = S && S.rec ? `data/${S.rec.rel}/` : `data/${dateId(w.date)}/${w.subject}/${w.subject}_${taskKey()}_trial${tr}/`;
    $("tpTakeName").textContent = S && S.rec ? S.rec.name : `${w.subject}_${taskKey()}_trial${tr}`;
    renderTaskGrid();
    const t = TASKS.find((x) => x.key === taskKey());
    $("taskInfo").textContent = t ? `${t.method}${t.start ? " · start: " + t.start : ""}` : "";
  }
  for (const id of ["date", "subject"]) $(id).addEventListener("change", () => { updateWho(); loadInfo(); refreshTrial(); loadFiles(); });
  $("taskSel").addEventListener("change", () => { LS.set("task", $("taskSel").value); updateWho(); refreshTrial(); });
  $("trial").addEventListener("input", updateWho);
  $("tpTake").onclick = () => { location.hash = "record"; setTimeout(() => $("trial").focus(), 50); };
  // Task picker: one icon button per task (tasks.json); the hidden <select id="taskSel"> keeps the value for the rest
  // of the page. Simple line figures (24 x 24, currentColor, like the ic-* set); unknown task keys get a plain figure.
  const FIG = (h, body) => `<circle cx="${h[0]}" cy="${h[1]}" r="2"/>${body}`;
  const TASK_ICONS = {
    walking: FIG([12, 4], '<path d="M12 6.5L11 13M11 13l-3 7M11 13l3.5 3.5-.5 4.5M11.7 8.5L8.5 11M11.7 8.5l3.3 2"/>'),
    sit2stand: '<path d="M3.5 7v6h6M3.5 13v8M9.5 13v8"/>' + FIG([15, 4], '<path d="M14.6 6.5L13 12l4.5 2v7M14.3 8.5l4 2"/>'),
    pickup: FIG([6.5, 8], '<path d="M8.5 9l7.5 2M16 11l-1 10M16 11l2.5 10M9.5 9.8l-1.5 7"/><circle cx="7.5" cy="19.8" r="1.2"/>'),
    flexion: FIG([5.5, 9], '<path d="M7.5 10H15M15 10l-1 11M15 10l2.5 11M8.5 10.5l-.5 6"/><path d="M18 4.5a6 6 0 0 1 1.5 5" /><path d="M19.5 9.5l.3-2.3M19.5 9.5l-2.1-1"/>'),
    lateral: FIG([8.5, 4.5], '<path d="M9.6 6.6L12 13M12 13l-2 8M12 13l2 8M10.4 8.6L6 11.5M10.4 8.6L14.5 6"/><path d="M18.5 13a7 7 0 0 0-2-6.5"/><path d="M16.5 6.5l.2 2.3M16.5 6.5l2.2.6"/>'),
    rotation: FIG([12, 4], '<path d="M12 6.5V13M12 13l-2.5 8M12 13l2.5 8M12 8.5L8 9.5M12 8.5l4-1"/><path d="M6.5 10.5a5.5 2 0 1 0 11-.3"/><path d="M17.5 10.2l-2.4-.2M17.5 10.2l-.8 2.1"/>'),
    lifting: FIG([12, 3.5], '<path d="M12 6v7M12 13l-3 8M12 13l3 8M12 8l-3 4M12 8l3 4"/><rect x="8" y="12" width="8" height="5" rx="1"/>'),
    frt: FIG([7, 5], '<path d="M7.6 7.4L9.5 14M9.5 14l-1 7M9.5 14l2.5 7M8.2 9H16"/><path d="M18 9h4M22 9l-2-1.8M22 9l-2 1.8"/>'),
    singleleg: FIG([12, 3.5], '<path d="M12 6v7M12 13v8M12 13l4 2.5-.6 4M12 8l-4 3M12 8l4 3"/>'),
  };
  const taskIcon = (k) => `<svg viewBox="0 0 24 24" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round">${TASK_ICONS[k] || FIG([12, 4], '<path d="M12 6.5V14M12 14l-3 7M12 14l3 7M12 9l-4 2M12 9l4 2"/>')}</svg>`;
  // Trials each task needs before step 4 counts as finished (2026-12-07, user: "after having all tasks with 3 trials
  // each recorded, make task recording step finished"): 3, or a task's own "trials" in tasks.json.
  const trialsNeeded = (t) => (Number.isInteger(t.trials) && t.trials >= 0 ? t.trials : 3);
  let TRIALS_DONE = {};                                     // task key -> saved trials of the participant on screen
  function renderTaskGrid() {
    const g = $("taskGrid"), cur = $("taskSel").value, dis = $("taskSel").disabled;
    const sig = JSON.stringify([TASKS.map((t) => [t.key, TRIALS_DONE[t.key] || 0]), cur, dis]);
    if (g.dataset.sig === sig) return;
    const hadFocus = g.contains(document.activeElement);
    g.dataset.sig = sig;
    g.innerHTML = TASKS.map((t) => `<button type="button" class="tpick${t.key === cur ? " on" : ""}" role="radio" aria-checked="${t.key === cur}" ` +
      `tabindex="${t.key === cur ? 0 : -1}" data-task="${esc(t.key)}"${dis ? " disabled" : ""} title="${esc(t.name)} · ${TRIALS_DONE[t.key] || 0}/${trialsNeeded(t)} trials recorded${t.method ? " · " + esc(t.method) : ""}">` +
      `${taskIcon(t.key)}<span>${esc(t.name.replace(/\s*\(.*\)\s*$/, ""))}</span></button>`).join("");
    if (hadFocus) { const b = g.querySelector(".tpick.on"); if (b) b.focus(); }
  }
  function pickTask(k) {
    if (!k || $("taskSel").disabled || k === $("taskSel").value) return;
    $("taskSel").value = k;
    $("taskSel").dispatchEvent(new Event("change"));
  }
  $("taskGrid").addEventListener("click", (e) => { const b = e.target.closest(".tpick"); if (b) pickTask(b.dataset.task); });
  $("taskGrid").addEventListener("keydown", (e) => {
    const keys = TASKS.map((t) => t.key), i = keys.indexOf($("taskSel").value);
    const step = { ArrowRight: 1, ArrowDown: 1, ArrowLeft: -1, ArrowUp: -1 }[e.key];
    let j = null;
    if (step) j = (i + step + keys.length) % keys.length;
    else if (e.key === "Home") j = 0;
    else if (e.key === "End") j = keys.length - 1;
    if (j == null) return;
    e.preventDefault();
    pickTask(keys[j]);
    const b = $("taskGrid").querySelector(".tpick.on"); if (b) b.focus();
  });
  async function loadTasks() {
    try { TASKS = await (await fetch("/static/tasks.json", { cache: "no-store" })).json(); } catch { TASKS = []; }
    $("taskSel").innerHTML = TASKS.map((t) => `<option value="${esc(t.key)}">${esc(t.name)}</option>`).join("") +
      "";
    const want = LS.get("task", TASKS[0] && TASKS[0].key);
    if ([...$("taskSel").options].some((o) => o.value === want)) $("taskSel").value = want;
    updateWho();
    markTasksDone();
  }
  async function refreshTrial() {
    if (S && S.rec) return;
    const w = who();
    const j = await api(`/api/next_trial?date=${encodeURIComponent(w.date)}&subject=${encodeURIComponent(w.subject)}&task=${encodeURIComponent(taskKey())}`).catch(() => null);
    if (j) { $("trial").value = j.trial; updateWho(); }
  }

  // ---------------- 3 · session / 4 · participant ----------------
  // One minimal form (2026-12-04, user): date, subject ID, name, group, age, sex, height, weight, notes. Fields that
  // older records hold (times, location, weather, team, health items…) are no longer asked for but are kept when
  // such a record is saved again (REC = the record as loaded).
  const PART = { name: "pi_name", age: "pi_age", sex: "pi_sex", height_cm: "heightCm", weight_kg: "pi_weight", group: "pi_group" };
  let REC = { session: null, participant: null };
  const fill = (map, d) => {
    for (const [k, id] of Object.entries(map)) {
      const el = $(id), v = d && d[k] != null ? String(d[k]) : "";
      // selects: match the option case-insensitively (older files and Excel edits may say "male" for "Male")
      const opt = el.tagName === "SELECT" && [...el.options].find((o) => o.value.toLowerCase() === v.toLowerCase());
      el.value = opt ? opt.value : v;
    }
  };
  const read = (map) => Object.fromEntries(Object.entries(map).map(([k, id]) => [k, $(id).value]));
  const bmiOf = (h, w) => (+h > 0 && +w > 0 ? (+w / ((+h / 100) ** 2)).toFixed(1) : "");
  async function loadInfo() {
    const w = who();
    const j = await api(`/api/info?date=${encodeURIComponent(w.date)}&subject=${encodeURIComponent(w.subject)}`).catch(() => null);
    if (!j) return;
    REC = { session: j.session_info || null, participant: j.participant || null };
    if (!PP) await loadParticipants();
    const reg = !j.participant && ppRow(w.subject);           // returning participant, new session day: start from the sheet
    const pd = j.participant || (reg && !reg.unregistered ? reg : null);
    fill(PART, pd);
    $("notes").value = (j.participant && j.participant.trial_notes) || "";
    $("subjHint").textContent = j.participant ? `Saved ${j.participant.saved} · session_record.json + participants.xlsx` :
      pd ? `Pre-filled from participants.xlsx (last session ${pd.last_session || "?"}): check and save for this session.` :
      "Not saved yet · one record: session_record.json in the subject folder, and a row in participants.xlsx.";
    $("piIdHint").textContent = `data/${dateId(w.date)}/${w.subject}/`;
    renderParticipants();
    markFlow("session", !!(j.session_info && j.participant));
    JIG = j.jig_alignment || null; setJigOff();
    if (j.jig_alignment) renderJig(j.jig_alignment); else { $("jigRes").innerHTML = ""; jigPill(null); }
    if (typeof loadSpineCal === "function") loadSpineCal();         // that participant's spine calibration
    markFlow("cal-jig", !!j.jig_alignment);
    renderJigCal(j.jig_calibration);
    return pd;
  }
  // Session and participant are one record (data/<date>/<subject>/session_record.json), saved by the one Save button.
  async function saveRecord() {
    if (cleanId($("pi_subject").value) !== who().subject && !(await applySubjectField())) return;
    const w = who(), p = read(PART);
    const session = { ...(REC.session || {}), date: w.date, subject: w.subject };
    const participant = { ...(REC.participant || {}), ...p, bmi: bmiOf(p.height_cm, p.weight_kg), trial_notes: $("notes").value, subject: w.subject };
    delete session.saved; delete participant.saved;
    const j = await tryApi("/api/info", { ...w, kind: "record", data: { session, participant } });
    if (!j) return;
    if (j.warning) toast(`session_record.json saved, but ${j.warning}`, true); else toast("Session & participant saved · participants.xlsx updated");
    await loadParticipants(); loadInfo();
    if (+participant.height_cm >= 100) saveSpineCal({ height_cm: +participant.height_cm });
  }
  // Subject ID in step 4: the same value as step 3's field (it names the folder). Changing it to an ID with no saved
  // information keeps what was typed in the form (a new participant), otherwise loads that participant.
  const cleanId = (s) => (s || "").trim().replace(/[^A-Za-z0-9_-]+/g, "");
  $("pi_subject").addEventListener("input", () => {
    const el = $("pi_subject"), c = cleanId(el.value);
    if (c !== el.value) { const p = el.selectionStart - (el.value.length - c.length); el.value = c; el.setSelectionRange(p, p); }
    $("piIdHint").textContent = c ? `Folder: data/${dateId(who().date)}/${c}/` : "Subject ID is needed: it names the recordings' folder.";
  });
  async function applySubjectField() {
    const id = cleanId($("pi_subject").value);
    if (!id) { $("pi_subject").value = who().subject; return false; }
    if (id === who().subject) return true;
    if (S && S.rec) { toast("Stop the recording first", true); $("pi_subject").value = who().subject; return false; }
    const typed = { ...read(PART), notes: $("notes").value };
    $("subject").value = id;
    updateWho();
    const pd = await loadInfo();
    refreshTrial(); loadFiles();
    const any = Object.values(typed).some((v) => v !== "");
    if (!pd && any) {                               // new ID, nothing saved for it: keep the typed form
      fill(PART, typed);
      $("notes").value = typed.notes;
      $("subjHint").textContent = `New Subject ID ${id}: press Save to keep this information.`;
    }
    $("piIdHint").textContent = `Folder: data/${dateId(who().date)}/${id}/`;
    return true;
  }
  $("pi_subject").addEventListener("change", applySubjectField);
  $("pi_subject").addEventListener("keydown", (e) => { if (e.key === "Enter") $("pi_subject").blur(); });

  $("btnSubjApply").onclick = saveRecord;

  // ---------------- 4 · all participants (data/participants.xlsx) ----------------
  let PP = null, ppOpen = null;
  const ppRow = (id) => PP && PP.items.find((p) => p.subject === id);
  async function loadParticipants() {
    const j = await api("/api/participants").catch(() => null);
    if (!j) return;
    PP = j;
    renderParticipants();
  }
  function setSubject(id) {
    if (S && S.rec) { toast("Stop the recording first", true); return; }
    $("subject").value = id;
    $("subject").dispatchEvent(new Event("change"));       // folder, form, trial number, file list follow
  }
  function renderParticipants() {
    if (!PP) return;
    const cur = who().subject, q = $("ppSearch").value.trim().toLowerCase();
    const list = PP.items.filter((p) => !q || [p.subject, p.name, p.group, p.sex, p.age, p.tasks.join(" ")].join(" ").toLowerCase().includes(q));
    $("ppCount").textContent = String(PP.items.filter((p) => !p.unregistered).length);
    $("ppCount").className = "pill" + (PP.items.length ? " ok" : "");
    if (PP.error) { $("ppList").innerHTML = `<p class="cap warn">${esc(PP.error)}</p>`; return; }
    if (!list.length) { $("ppList").innerHTML = `<div class="empty">${PP.items.length ? "No match." : "No participants yet: fill the form below and press Save."}</div>`; return; }
    const num = (v, d = 0) => (v === "" || v == null || isNaN(+v) ? "—" : (+v).toFixed(d));
    const rows = list.map((p) => {
      const on = p.subject === cur, open = p.subject === ppOpen;
      const recs = open ? `<tr class="pp-recs"><td colspan="10">${p.recent.length ? p.recent.map((r) =>
        `<a class="pp-rec" href="/review?rel=${encodeURIComponent(r.rel)}" title="Open in Data review">` +
        `<span class="mono">${esc(r.date)}</span> ${esc(taskName(r.task))} · trial ${String(r.trial).padStart(2, "0")}</a>`).join("") :
        '<span class="hint">No recordings yet.</span>'}</td></tr>` : "";
      return `<tr class="pp-row${on ? " on" : ""}" data-id="${esc(p.subject)}">` +
        `<td><b>${esc(p.subject)}</b>${on ? ' <span class="pill ok">selected</span>' : ""}${p.unregistered ? ' <span class="pill warn" title="Has recordings but no participant information">no info</span>' : ""}</td>` +
        `<td class="pp-name">${esc(p.name || "")}</td><td>${num(p.age)}</td><td>${esc(p.sex || "—")}</td><td>${num(p.height_cm, 1)}</td><td>${num(p.weight_kg, 1)}</td>` +
        `<td>${esc(p.group || "—")}</td><td class="mono">${esc(p.last_seen || "—")}</td>` +
        `<td><button class="btn small ghost pp-tg" type="button" title="Show the recordings">${p.recordings} <i class="ic ic-${open ? "chev-up" : "chev-down"}" aria-hidden="true"></i></button></td>` +
        `<td>${on ? "" : '<button class="btn small pp-sel" type="button">Select</button>'}</td></tr>` + recs;
    }).join("");
    $("ppList").innerHTML = `<table class="pp-table"><thead><tr><th>Subject ID</th><th>Name</th><th>Age</th><th>Sex</th><th>Height cm</th><th>Weight kg</th>` +
      `<th>Group</th><th>Last session</th><th>Recordings</th><th></th></tr></thead><tbody>${rows}</tbody></table>`;
    for (const tr of $("ppList").querySelectorAll(".pp-row")) {
      const id = tr.dataset.id;
      tr.querySelector(".pp-tg").onclick = (e) => { e.stopPropagation(); ppOpen = ppOpen === id ? null : id; renderParticipants(); };
      const sel = tr.querySelector(".pp-sel");
      if (sel) sel.onclick = (e) => { e.stopPropagation(); setSubject(id); toast(`${id} selected: recordings go to data/${dateId(who().date)}/${id}/`); };
      tr.ondblclick = () => setSubject(id);
    }
    $("ppFoot").textContent = `Select a participant to record them: it sets the Subject ID and fills the form below. ` +
      `Next free ID: ${PP.next_id} · ${PP.file}`;
  }
  const taskName = (k) => (k === "jigcal" ? "Six-face jig calibration" : k === "static" ? "Static (quiet standing)" : k === "calstill" ? "Calibration · still hold" : k === "calbend" ? "Calibration · forward bend" : k === "calrezero" ? "Calibration · heading re-zero" : (TASKS.find((t) => t.key === k) || {}).name || k);
  $("ppSearch").addEventListener("input", renderParticipants);
  $("btnPpRefresh").onclick = loadParticipants;
  $("btnPpExcel").onclick = () => tryApi("/api/open_participants", {});
  $("btnPpNew").onclick = async () => {
    await loadParticipants();
    if (!PP) return;
    setSubject(PP.next_id);
    toast(`New participant ${PP.next_id}: fill the form and press Save`);
    setTimeout(() => $("pi_name").focus(), 300);
  };

  // ---------------- 1 · connect ----------------
  $("addr").value = LS.get("addr", "192.168.4.1");
  async function pollBoards() {
    const j = await api("/api/boards").catch(() => null);
    if (!j) return;
    const cur = S && S.link && S.link.connected ? S.link.addr : null;
    $("wifiList").innerHTML = j.wifi.length ? j.wifi.map((b) => {
      const a = `${b.ip}:${b.port}`;
      const bars = b.rssi ? Math.max(0, Math.min(4, Math.round((b.rssi + 95) / 10))) : 0;
      return `<div class="brow${a === cur ? " cur" : ""}"><span class="dot ${a === cur ? "on" : ""}"></span>
        <b>${esc(b.name)}</b><span class="mono">${esc(a)}</span>
        <span class="hint">${b.mode === "ap" ? "own network" : esc(b.ssid)}${b.rssi ? ` · ${b.rssi} dBm <span class="bars" title="${bars} of 4">${[0, 1, 2, 3].map((i) => `<i${i < bars ? ' class="on"' : ""}></i>`).join("")}</span>` : ""}${b.client && a !== cur ? " · in use" : ""}</span>
        <button class="btn small" data-addr="${esc(a)}">${a === cur ? "Reconnect" : "Connect"}</button></div>`;
    }).join("") : `<div class="empty">No bridge heard yet. Is the PC on the same WiFi (or the bridge's own IMU-WIFI-xxxx network)?</div>`;
    $("beaconHint").textContent = j.beacon_error ? j.beacon_error + " — enter the address below." :
      "Bridges announce themselves every second (UDP 3334). If none shows, allow Python in the Windows firewall or type the address.";
    for (const b of $("wifiList").querySelectorAll("button[data-addr]")) b.onclick = () => connect("wifi", b.dataset.addr);
    const sel = $("usbPort"), was = sel.value;
    sel.innerHTML = j.usb.length ? j.usb.map((p) => `<option value="${esc(p.port)}">${esc(p.port)} · ${esc(p.desc)}${p.teensy ? " (Teensy)" : ""}</option>`).join("")
      : `<option value="">no serial port</option>`;
    if (was && [...sel.options].some((o) => o.value === was)) sel.value = was;
    // dongle ports: Espressif USB devices first
    const dg = $("dgPort"), dwas = dg.value, dl = [...j.usb].sort((a, b) => (b.esp ? 1 : 0) - (a.esp ? 1 : 0));
    const dh = dl.length ? dl.map((p) => `<option value="${esc(p.port)}">${esc(p.port)} · ${esc(p.desc)}${p.esp ? " (ESP32)" : ""}</option>`).join("")
      : `<option value="">no serial port</option>`;
    if (dg.dataset.h !== dh) { dg.dataset.h = dh; dg.innerHTML = dh; if (dwas && [...dg.options].some((o) => o.value === dwas)) dg.value = dwas; }
  }
  // ---------------- USB dongle (ESP-NOW) and link test ----------------
  const kindName = (k) => (k === "wifi" ? "WiFi" : k === "dongle" ? "Dongle" : "USB");
  function ltLine(r) {
    if (!r) return "";
    const f = r.frames || {}, d = r.delay, p = r.ping || {}, ra = r.radio;
    const parts = [`${r.label || "test"} · ${r.seconds} s · ${kindName(r.link && r.link.kind)}${r.extras ? " · acc + gyro on" : ""}`,
      `frames ${f.received}/${f.expected} (${f.loss_pct != null ? (+f.loss_pct).toFixed(2) : "?"} % lost, longest gap ${f.longest_gap_ms ?? 0} ms)`];
    if (d) parts.push(`delay p50 ${d.p50_ms} · p95 ${d.p95_ms} · max ${d.max_ms} ms`);
    parts.push(p.answered ? `ping ${p.p50_ms} ms (p95 ${p.p95_ms}, ${p.answered}/${p.sent} answered)` : `ping: no answer (${p.sent} sent)`);
    if (ra) parts.push(`radio: ${ra.stream_loss_pct != null ? (+ra.stream_loss_pct).toFixed(2) : "?"} % of frame packets lost, ${(ra.bridge && ra.bridge.now_retx) ?? "?"} repeats` +
      (ra.rssi_at_dongle ? `, ${ra.rssi_at_dongle.mean} dBm (min ${ra.rssi_at_dongle.min})` : ""));
    parts.push(`${r.throughput_kbit_s} kbit/s`);
    if (r.last_sd_fetch) parts.push(`last SD fetch ${r.last_sd_fetch.kB_s} kB/s`);
    return parts.join(" · ");
  }
  function renderDongle() {
    const l = S.link || {}, d = S.dongle, on = l.kind === "dongle" && !!l.connected, up = on && d && d.link === "1";
    const tot = d ? (+d.rx_s || 0) + (+d.lost || 0) : 0;
    $("dgState").textContent = !on ? "not connected" : !d ? "waiting for the dongle's status…"
      : up ? `linked to ${d.peer} · ch ${d.ch} · ${d.rssi} dBm · ${d.lost} of ${tot} frame packets lost · ${d.retx} repeats`
        : `no bridge linked · looking on channel ${d.ch}${d.pair !== "any" ? " for " + d.pair : ""}`;
    const seen = on ? (S.dongle_seen || []) : [];
    const sh = seen.length ? seen.map((b) => {
      const cur = up && d.peer_mac === b.mac, paired = d && d.pair === b.mac;
      return `<div class="brow${cur ? " cur" : ""}"><span class="dot ${cur ? "on" : ""}"></span><b>${esc(b.name)}</b><span class="mono">${esc(b.mac)}</span>
        <span class="hint">ch ${esc(b.ch)} · ${esc(b.rssi)} dBm${cur ? " · linked to this dongle" : b.linked === "1" ? " · has a dongle" : " · free"}${paired ? " · paired" : ""}</span>
        <button class="btn small" data-mac="${esc(b.mac)}"${paired ? " disabled" : ""} title="Use only this bridge with this dongle (kept in the dongle)">${paired ? "Paired" : "Pair"}</button></div>`;
    }).join("") : `<div class="empty">${on ? "No bridge heard yet: is the body module powered and running esp32_wifi_bridge 1.2 or newer?" : "Bridges the dongle hears show here."}</div>`;
    if ($("dgSeen").dataset.h !== sh) {
      $("dgSeen").dataset.h = sh; $("dgSeen").innerHTML = sh;
      for (const b of $("dgSeen").querySelectorAll("button[data-mac]")) b.onclick = () => tryApi("/api/dongle", { pair: b.dataset.mac });
    }
    $("dgRate").disabled = !on || !d; $("dgAny").disabled = !on || !d || d.pair === "any";
    if (d && document.activeElement !== $("dgRate")) $("dgRate").value = d.rate || "0";
    const t = S.linktest || {};
    $("btnLinkTest").disabled = !l.connected || !!t.running;
    $("ltState").textContent = t.running ? `running · ${Math.min(t.elapsed, t.seconds).toFixed(0)} / ${t.seconds} s` : t.error ? "failed: " + t.error : "";
    const out = t.result ? ltLine(t.result) : "No test yet. Results are saved in data/link_tests.";
    if ($("ltOut").textContent !== out) $("ltOut").textContent = out;
  }
  $("connDongle").onclick = () => connect("dongle", $("dgPort").value);
  $("dgRate").onchange = () => tryApi("/api/dongle", { rate: +$("dgRate").value });
  $("dgAny").onclick = () => tryApi("/api/dongle", { pair: "any" });
  $("btnLinkTest").onclick = async () => {
    if (await tryApi("/api/linktest", { seconds: +$("ltSecs").value, extras: $("ltExtras").checked, label: $("ltLabel").value.trim() })) toast("Link test started");
  };
  setInterval(() => { if (ROUTE === "connect") pollBoards(); }, 2000);
  async function connect(kind, addr) {
    if (kind === "wifi") { $("addr").value = addr; LS.set("addr", addr); }
    if (await tryApi("/api/connect", { kind, addr })) toast(`Connecting to ${addr}…`);
  }
  $("connWifi").onclick = () => connect("wifi", $("addr").value.trim());
  $("addr").addEventListener("keydown", (e) => { if (e.key === "Enter") $("connWifi").click(); });
  $("connUsb").onclick = () => connect("usb", $("usbPort").value);
  $("disconnect").onclick = () => tryApi("/api/disconnect", {});
  $("cmdStatus").onclick = () => tryApi("/api/command", { cmd: "s" });
  $("optFill").onchange = () => tryApi("/api/settings", { auto_fill: $("optFill").checked });
  $("optAuto").onchange = () => tryApi("/api/settings", { auto_connect: $("optAuto").checked });
  $("optExtras").onchange = () => tryApi("/api/settings", { record_extras: $("optExtras").checked });
  $("optRezero").onchange = () => tryApi("/api/settings", { rezero_auto_start: $("optRezero").checked });

  // ---------------- start / stop beep ----------------
  // The server asks for a tone when a recording starts and when Stop arrives (stream message "b", server.py _beep);
  // one open page plays it and tells the server when the tone began (POST /api/beep -> events.csv beep_start /
  // beep_stop). Same tones as the MVC / RVC cues (mvc.js): high = start, low = stop. A browser only lets a page make
  // sound after a click or key press in it, so the audio is switched on with the first one.
  const TONES = { start: [1320, 350], stop: [440, 350], rezero: [880, 120] };   // rezero: two short tones = heading restored
  let AC = null;
  function audioOn() {
    try {
      AC = AC || new (window.AudioContext || window.webkitAudioContext)();
      if (AC.state !== "running") AC.resume();
    } catch { /* no audio */ }
  }
  for (const ev of ["pointerdown", "keydown"]) document.addEventListener(ev, audioOn, { capture: true, passive: true });
  function playTone(kind, delay = 0) {            // -> {hz, ms, onset (performance.now() scale, ms), latency_ms} | null
    if (!AC || AC.state !== "running") return null;
    const [hz, ms] = TONES[kind], d = ms / 1000;
    try {
      const o = AC.createOscillator(), g = AC.createGain();
      o.frequency.value = hz; o.connect(g); g.connect(AC.destination);
      const t = AC.currentTime + 0.03 + delay;      // a little ahead, so the tone starts cleanly at a known time
      g.gain.setValueAtTime(0, t); g.gain.linearRampToValueAtTime(0.5, t + 0.005);   // sharp onset: easy to find in a video's sound
      g.gain.setValueAtTime(0.5, t + d - 0.04); g.gain.linearRampToValueAtTime(0, t + d);
      o.start(t); o.stop(t + d + 0.02);
      // when the speakers start sounding it: the audio clock mapped to this page's clock (getOutputTimestamp is the
      // sample now leaving the device); without it the browser's latency estimate is added to the scheduled time
      const lat = ((AC.outputLatency || 0) + (AC.baseLatency || 0)) * 1000;
      const ts = AC.getOutputTimestamp ? AC.getOutputTimestamp() : null;
      const onset = ts && ts.contextTime > 0 ? ts.performanceTime + (t - ts.contextTime) * 1000
        : performance.now() + (t - AC.currentTime) * 1000 + lat;
      return { hz, ms, onset, latency_ms: Math.round(lat * 10) / 10 };
    } catch { return null; }
  }
  async function onBeep(b) {
    if (!b || !TONES[b.kind] || !AC || AC.state !== "running") return;   // a page not clicked yet stays silent
    const run = () => {                           // one page only: the first to get here marks the tone as taken
      const done = LS.get("beepDone", null);
      if (done && done[0] === b.boot && done[1] >= b.n) return;
      LS.set("beepDone", [b.boot, b.n]);
      const p = playTone(b.kind);
      if (!p) return;
      if (b.kind === "rezero") { playTone(b.kind, 0.2); return; }   // belongs to no recording: nothing to log
      setTimeout(() => api("/api/beep", { n: b.n, kind: b.kind, hz: p.hz, ms: p.ms, latency_ms: p.latency_ms, age_ms: performance.now() - p.onset }).catch(() => {}),
        Math.max(0, p.onset - performance.now()) + 40);
    };
    if (navigator.locks) await navigator.locks.request("imuwl-beep", run); else run();
  }
  $("optBeep").onchange = () => tryApi("/api/settings", { beep: $("optBeep").checked });
  // Magnetometer comparison: rotation vector (with magnetometer) + magnetic field next to the game rotation vector
  $("optMag").onchange = async () => {
    const hz = +$("optMag").value;
    const j = await tryApi("/api/settings", { mag_hz: hz });
    if (j) toast(hz ? `Magnetometer comparison on (${hz} Hz): trials also get mag.csv` : "Magnetometer comparison off");
  };
  $("btnBeepTest").onclick = () => { audioOn(); if (!playTone("start")) { setTimeout(() => { playTone("start"); playTone("stop", 0.6); }, 150); } else playTone("stop", 0.6); };
  // ---------------- hardware reset (firmware 2.1: #L #M #P #T, bridge 'Z') ----------------
  async function hwReset(what, target, label) {
    if (what === "all" && !confirm("Reset all devices?\n\nFrees both I2C buses, then power-cycles both buses: both muxes and all IMUs " +
      "start again (about 2 s without data). Every IMU's heading restarts, so capture the jig alignment again afterwards.\n" +
      "The Teensy and the WiFi bridge keep running.")) return;
    let j = await tryApi("/api/reset", { what, target });
    if (j && j.need_force) {
      if (!confirm(`${j.msg}.\n\n${label} anyway?`)) return;
      j = await tryApi("/api/reset", { what, target, force: true });
    }
    if (j && j.ok) toast(`${label}: sent`);
  }
  window.hwReset = hwReset;
  $("rstAuto").onchange = () => tryApi("/api/reset", { what: "auto", on: $("rstAuto").checked });
  for (const id of ["rstTable", "rstMenuTable"]) $(id).addEventListener("click", (e) => {
    const b = e.target.closest("[data-rst]"); if (!b || b.disabled) return;
    hwReset(b.dataset.rst, b.dataset.tgt || "", b.dataset.label);
  });
  // top-bar "Hardware reset" menu: the same buttons as the card in step 1, reachable from every step
  function rstMenu(open) {
    $("rstMenu").classList.toggle("hidden", !open);
    $("btnRst").setAttribute("aria-expanded", open ? "true" : "false");
  }
  $("btnRst").onclick = (e) => { e.stopPropagation(); rstMenu($("rstMenu").classList.contains("hidden")); };
  $("rstMenuMore").onclick = () => rstMenu(false);
  document.addEventListener("click", (e) => { if (!e.target.closest(".rstnav")) rstMenu(false); });
  document.addEventListener("keydown", (e) => { if (e.key === "Escape") rstMenu(false); });
  const RST_EV = { pulse: "reset", soft: "soft reset", off: "power off", on: "power on", reboot: "reboot", refused: "refused",
    recovered: "recovered", stuck: "still stuck", set: "set" };
  function renderReset() {
    const W = (S.conn && S.conn.wires) || {}, conn = S.link && S.link.connected, wifi = S.link && (S.link.kind === "wifi" || S.link.kind === "dongle");
    const exI = S.excluded_imus || [];             // excluded IMUs (Connection check) are not marked as down
    const fw = W.imu_rst != null, okOf = (n) => exI.includes(n) || (S.pods.find((p) => p.name === n) || {}).ok;
    const btn = (what, tgt, text, label, wired, bad) =>
      `<button class="btn small ghost${bad ? " bad" : ""}" data-rst="${what}" data-tgt="${tgt}" data-label="${esc(label)}"` +
      `${conn && wired ? "" : " disabled"} title="${esc(wired ? label : label + ": not wired in the firmware")}">${esc(text)}</button>`;
    const names = S.board_pods && S.board_pods.length ? S.board_pods     // every IMU of the board, in mux order
      : S.pods.length ? S.pods.map((p) => p.name) : ["T1", "T7", "T12", "L3", "L5", "S2"];
    const ir = W.imu_rst || "", mr = W.mux_rst || "", bp = W.bus_pwr || "";
    const busDown = (b) => conn && names.filter((n, i) => (i < 3) === (b === "A")).every((n) => !okOf(n));
    const anyDown = conn && names.some((n) => !okOf(n));
    const both = (w) => w.includes("1");                         // a "both buses" button needs the wire on at least one
    const rows = [
      ["All devices", btn("all", "", "Reset all devices", "Reset all devices", fw, anyDown) +
        `<span class="nw" title="Frees both I2C buses, then power-cycles both buses (muxes + all IMUs restart). The Teensy and the WiFi bridge keep running.">` +
        `buses + muxes + IMUs · not Teensy / bridge</span>`],
      ["IMU", names.map((n, i) => btn("imu", n, n, `Reset ${n}`, true, conn && !okOf(n))).join("") +
        btn("imu", "all", "All IMUs", "Reset all IMUs", true, false) +
        `<span class="nw">${fw ? (ir.includes("0") ? `RST wire: ${names.filter((n, i) => ir[i] === "1").join(" ") || "none"} (others soft)` : "RST wires: all") : ""}</span>`],
      ["I2C bus", ["A", "B"].map((b) => btn("bus", b, `Recover bus ${b}`, `Recover I2C bus ${b} (up to 9 SCL clocks, then START + STOP)`, fw, busDown(b))).join("") +
        btn("bus", "all", "Both buses", "Recover both I2C buses", fw, false) +
        `<span class="nw">frees a chip holding SDA low · no wires</span>`],
      ["Mux", ["A", "B"].map((b, k) => btn("mux", b, `Mux ${b}`, `Reset Mux ${b}`, mr[k] === "1", busDown(b))).join("") +
        btn("mux", "all", "Both muxes", "Reset both muxes", both(mr), false)],
      ["Bus power", ["A", "B"].map((b, k) => btn("pwr", b, `Power-cycle bus ${b}`, `Power-cycle bus ${b}`, bp[k] === "1", busDown(b))).join("") +
        btn("pwr", "all", "Both buses", "Power-cycle both buses", both(bp), false) +
        `<span class="nw">mux + 3 IMUs, 0.3 s off</span>`],
      ["Teensy", btn("teensy", "", "Reboot Teensy", "Reboot the Teensy", fw, false)],
      ["WiFi bridge", btn("bridge", "", "Restart bridge", "Restart the WiFi bridge", wifi, false) + (wifi ? "" : `<span class="nw">WiFi / dongle only</span>`)],
    ];
    const h = rows.map(([k, v]) => `<tr><th>${esc(k)}</th><td>${v}</td></tr>`).join("");
    for (const id of ["rstTable", "rstMenuTable"]) if ($(id).dataset.h !== h) { $(id).dataset.h = h; $(id).innerHTML = h; }
    const down = conn && names.filter((n) => !okOf(n));       // top-bar button: red when an IMU is not running
    $("btnRst").classList.toggle("bad", !!(down && down.length));
    $("btnRst").title = down && down.length ? `Hardware reset · not running: ${down.join(" ")}` :
      "Hardware reset: IMUs, I2C buses, muxes, bus power, Teensy, bridge (from any step)";
    $("rstAuto").checked = W.auto === "1"; $("rstAuto").disabled = !conn || !fw;
    const pill = $("rstPill");
    if (!conn) { pill.textContent = "—"; pill.className = "pill"; }
    else if (!fw) { pill.textContent = "NEEDS FIRMWARE 2.1"; pill.className = "pill warn"; }
    else {
      const n = [...ir].filter((c) => c === "1").length + [...mr].filter((c) => c === "1").length + [...bp].filter((c) => c === "1").length;
      pill.textContent = `${n} RESET WIRES · AUTO ${W.auto === "1" ? "ON" : "OFF"}`; pill.className = "pill " + (n ? "good" : "warn");
    }
    $("rstMenuPill").textContent = pill.textContent; $("rstMenuPill").className = pill.className;
    const ev = ((S.conn && S.conn.resets) || []).slice().reverse();
    const lh = ev.length ? ev.map((e) => {
      const tm = new Date(e.t * 1000).toTimeString().slice(0, 8);
      const what = { imu: e.target, mux: `Mux ${e.target}`, pwr: `bus ${e.target}`, bus: `I2C bus ${e.target}`, teensy: "Teensy", auto: "automatic resets", i2c: `I2C clock ${e.target} kHz` }[e.what] || e.what;
      const tail = (e.event === "refused" ? ` (${e.why})` : e.what === "bus" ? ` (${(e.why || "").replace("clocks:", "").replace(",", " clocks, ")})` : "") +
        (e.by === "auto" || e.by === "boot" ? ` · ${e.by}` : "");
      return `<li class="${e.event === "refused" || e.by === "auto" ? "warn" : ""}"><span class="t">${tm}</span>${esc(what)} ${esc(e.what === "auto" ? e.event : RST_EV[e.event] || e.event)}${esc(tail)}</li>`;
    }).join("") : `<li class="t">none since connecting</li>`;
    if ($("rstLog").dataset.h !== lh) { $("rstLog").dataset.h = lh; $("rstLog").innerHTML = lh; }
  }

  // ---------------- IMU restarts: why each IMU was lost, and whether its heading survived (firmware 2.4) ----------------
  $("rsKhz").addEventListener("click", (e) => {
    const b = e.target.closest("[data-khz]"); if (!b || b.disabled || b.classList.contains("on")) return;
    hwReset("i2c", b.dataset.khz, `I2C clock ${b.dataset.khz} kHz`);
  });
  const RS_WHY = { i2c: "I2C errors", silent: "silent", selfreset: "chip restarted", "": "lost" };
  const RS_BY = { self: "restarted by itself", host: "reset by the board", unknown: "set up again", none: "" };
  function renderRestarts() {
    const R = (S.conn && S.conn.restarts) || { per: {}, events: [], boots: 0 }, conn = S.link && S.link.connected;
    const names = S.board_pods && S.board_pods.length ? S.board_pods : ["T1", "T7", "T12", "L3", "L5", "S2"];
    const z = { i2c: 0, silent: 0, selfreset: 0, other: 0, kept: 0, restarted: 0 };
    const cell = (v, cls) => `<td class="${v ? cls : "zero"}">${v}</td>`;
    let tot = { ...z };
    const body = names.map((n, i) => {
      const d = R.per[n] || z;
      for (const k in tot) tot[k] += d[k] || 0;
      return `<tr><th>${esc(n)}</th><td class="bus">${i < 3 ? "A" : "B"}</td>${cell(d.i2c + d.other, "warn")}${cell(d.silent, "warn")}` +
        `${cell(d.selfreset, "bad")}${cell(d.kept, "good")}${cell(d.restarted, "bad")}</tr>`;
    }).join("");
    const h = `<thead><tr><th>IMU</th><th>bus</th><th title="10 I2C transfers in a row failed">lost: I2C errors</th>` +
      `<th title="It answered but sent no report for 0.3 s">lost: silent</th><th title="The BNO085 sent its own start-up message: it restarted by itself">chip restarted</th>` +
      `<th title="Came back without any reset: same heading">heading kept</th><th title="Reset: new heading (re-zero or new jig alignment)">restarted</th></tr></thead>` +
      `<tbody>${body}<tr class="tot"><th colspan="2">Teensy starts</th><td colspan="5" class="${R.boots ? "bad" : "zero"}">${R.boots}` +
      `${R.boot_cause ? ` · last start: ${esc(R.boot_cause)}` : ""}</td></tr></tbody>`;
    if ($("rsTable").dataset.h !== h) { $("rsTable").dataset.h = h; $("rsTable").innerHTML = h; }
    const pill = $("rsPill"), since = R.since ? new Date(R.since * 1000).toTimeString().slice(0, 5) : "";
    if (!conn) { pill.textContent = "—"; pill.className = "pill"; }
    else if (!R.fw_reports) { pill.textContent = "NEEDS FIRMWARE 2.4"; pill.className = "pill warn"; }
    else if (!tot.restarted && !R.boots && !tot.kept) { pill.textContent = `NONE SINCE ${since}`; pill.className = "pill good"; }
    else { pill.textContent = `${tot.restarted + (R.boots ? ` + ${R.boots} TEENSY` : "")} RESTARTED · ${tot.kept} KEPT · SINCE ${since}`;
      pill.className = "pill " + (tot.restarted || R.boots ? "warn" : "good"); }
    for (const b of $("rsKhz").querySelectorAll("button")) {
      b.classList.toggle("on", conn && R.i2c_khz === +b.dataset.khz); b.disabled = !conn || !R.fw_reports;
    }
    // what the counts point to (only what the counts themselves show)
    const busOf = (k) => names.filter((n, i) => (i < 3) === (k === "A")).reduce((a, n) => a + ((R.per[n] || z).i2c || 0), 0);
    const hints = [];
    if (!R.fw_reports && conn) hints.push("This Teensy firmware resets an IMU on every loss and gives no cause: upload firmware 2.4 (firmware/teensy_imu_wifi).");
    if (R.boots) hints.push(`The Teensy itself started ${R.boots} time(s): every IMU restarts with it. “power-up” = its 5 V supply dropped or was switched (battery, USB cable, power bank cutting out); a firmware upload reads the same.`);
    if (tot.selfreset) hints.push("Chip restarted: the BNO085 itself started again. A dip of its 3.3 V does that, so check the red / black wires of its cable and the connector first (not SDA / SCL).");
    if (busOf("A") + busOf("B")) hints.push(`I2C errors: bus A ${busOf("A")}, bus B ${busOf("B")}. All three IMUs of a bus at the same moment = the cable or connector between the Teensy and that mux; one IMU = its own cable.` +
      (R.i2c_khz === 400 ? " To test the signal itself, switch to 100 kHz and repeat the same movement." : ""));
    const ht = hints.join(" ");
    if ($("rsHint").textContent !== ht) $("rsHint").textContent = ht;
    const ev = (R.events || []).slice().reverse();
    const lh = ev.length ? ev.map((e) => {
      const tm = new Date(e.t * 1000).toTimeString().slice(0, 8);
      const txt = e.kind === "imu_lost" ? `${e.target} lost: ${RS_WHY[e.cause] || e.cause}`
        : e.kind === "imu_back" ? `${e.target} back, heading kept (${e.down_ms} ms)`
        : e.kind === "imu_restart" ? `${e.target} restarted: ${RS_BY[e.reset_by] || e.reset_by} (${e.down_ms} ms)`
        : e.kind === "teensy_boot" ? `Teensy started: ${e.note}`
        : e.kind === "imu_cause" ? `${e.target} says: ${e.note}`
        : e.kind === "vdip" ? e.note
        : e.kind === "radio" ? `radio link ${e.note}` : `bus ${e.target}: ${e.note}`;
      // firmware 2.7: where the fault was while it was down (mux not answering = Teensy-mux cable; IMU not answering = its own cable)
      const wh = (e.nomux !== "" && e.nomux != null && (e.kind === "imu_back" || e.kind === "imu_restart"))
        ? ` · mux silent ${e.nomux}x, IMU silent ${e.noimu}x` : "";
      const ok = e.kind === "imu_back" || e.kind === "radio" || (e.kind === "imu_cause" && e.imu_cause !== 1);
      return `<li class="${ok ? "" : "warn"}"><span class="t">${tm}</span>${esc(txt + wh)}${e.recording ? " · rec" : ""}</li>`;
    }).join("") : `<li class="t">none since the GUI started</li>`;
    if ($("rsLog").dataset.h !== lh) { $("rsLog").dataset.h = lh; $("rsLog").innerHTML = lh; }
  }

  function renderLinkTables() {
    const l = S.link || {}, b = S.board || {}, br = S.bridge, inf = S.info || {};
    const rows = [
      ["link", l.connected ? `${kindName(l.kind)} ${l.addr}` : (l.want ? `retrying ${l.want[1]}` : "not connected")],
      ["frames", `${S.rate_hz.toFixed(1)} Hz at the PC (board ${S.expected_hz} Hz)`],
      ["link quality", `${l.drops} drop(s) · ${l.bad_packets} bad packet(s) · ${(l.rx_bytes / 1e6).toFixed(1)} MB`],
    ];
    if (br) rows.push(["bridge", `${br.name} · ${br.mode === "ap" ? "own network" : br.mode === "sim" ? "simulator" : br.ssid} · ${br.ip}`],
      ["WiFi signal", +br.rssi ? `${br.rssi} dBm (ch ${br.ch})` : `own network (ch ${br.ch})`]);
    const dg = l.kind === "dongle" ? S.dongle : null;
    if (dg) rows.push(["dongle", `${dg.name} ${dg.ver} · ${dg.link === "1" ? `linked to ${dg.peer}` : "no bridge linked"} · ch ${dg.ch} · rate ${["1", "2", "5.5", "11", "6", "12", "24"][+dg.rate] || "?"} Mbps`],
      ["radio", dg.link === "1" ? `${dg.rssi} dBm at the dongle${br && +br.now_rssi ? `, ${br.now_rssi} dBm at the bridge` : ""} · ${dg.lost} frame packets lost · ${dg.retx} + ${(br && br.now_retx) || 0} repeats` : "—"]);
    if (inf.fw) rows.push(["firmware", `${inf.fw} ${inf.ver} · ${inf.npods} IMUs · accel/gyro ${S.extras ? "on" : "off"}`]);
    if (b.sd) rows.push(["SD card", b.sd === "ok" ? `OK · ${b.free_mb} MB free · ${b.file}` : b.sd === "off" ? "not built in" : "MISSING"]);
    if (b.i2c_err) rows.push(["Teensy", `I2C errors ${b.i2c_err} · missed frames ${b.missed} · up ${b.up_s} s`]);
    $("linkTable").innerHTML = rows.map(([k, v]) => `<tr><th>${esc(k)}</th><td>${esc(v)}</td></tr>`).join("");
    $("linkNote").textContent = l.error && !l.connected ? l.error : "";
    $("linkNote").title = $("linkNote").textContent;
    $("optRezero").checked = !!S.settings.rezero_auto_start;
    $("optFill").checked = !!S.settings.auto_fill; $("optAuto").checked = !!S.settings.auto_connect; { const known = "record_extras" in S.settings;   // missing: the server still runs older code (restart it)
      $("optExtras").checked = known && !!S.settings.record_extras; $("optExtras").disabled = !known;
      $("optExtras").parentElement.title = known ? "" : "The server runs older code that does not know this option: close the IMU Wireless server window and open IMU Record again."; }
    const E = S.expected_hz || 100;
    $("podTable").innerHTML = `<thead><tr><th>IMU</th><th>where</th><th>addr</th><th>Hz</th><th>fresh</th><th></th></tr></thead><tbody>` +
      (S.pods.length ? S.pods.map((p) => {
        const good = p.ok && (p.hz == null || p.hz > 0.9 * E);
        return `<tr><td><b>${esc(p.name)}</b></td><td>${esc(p.where ? "mux " + p.where[0] + " ch" + p.where.slice(1) : "")}</td><td>${p.addr ? "0x" + esc(p.addr) : ""}</td>
        <td>${p.hz != null ? p.hz.toFixed(1) : "—"}</td><td>${p.fresh_pct != null ? p.fresh_pct.toFixed(0) + " %" : "—"}</td>
        <td><span class="st ${good ? "good" : p.ok ? "warn" : "bad"}">${good ? "OK" : p.ok ? "SLOW" : "NO DATA"}</span></td></tr>`;
      }).join("") : `<tr><td colspan="6">No board.</td></tr>`) + "</tbody>";
  }

  // ---------------- status tiles, top bar, banners ----------------
  // Step 1 "Connect & check" in the step strip (2026-12-11, user, with every card green and Cameras "Off": "This
  // should be checked done on the nav bar"; no rule existed for this step, so it was never marked). Done = each
  // of the six cards is green, or "Off" because that part is switched off in Settings (trials without video /
  // EMG / IMU), and at least one is green. A yellow or red card, or a part that is on but not connected, is not
  // done. The mark follows the cards live: it goes away when the link drops and comes back with it.
  const TILE_IDS = ["stWifi", "stLink", "stImu", "stSd", "stCam", "stEmg"], TILE_STATE = {};
  function tile(id, cls, big, small) {
    const t = $(id);
    t.className = "stile " + cls;
    t.querySelector("b").textContent = big;
    t.querySelector(".sd").textContent = small;
    TILE_STATE[id] = /^ok\b/.test(cls) ? "ok" : cls === "" && big === "Off" ? "off" : "no";
    if (TILE_IDS.every((k) => TILE_STATE[k]))      // wait until every card has been drawn once
      markFlow("connect", TILE_IDS.every((k) => TILE_STATE[k] !== "no") && TILE_IDS.some((k) => TILE_STATE[k] === "ok"));
  }
  // ---------------- top bar: IMU / EMG configuration summary ----------------
  function topPop(which, open) {
    for (const [k, chip, pop] of [["imu", "rateChip", "imuPop"], ["emg", "emgChip", "emgPop"]]) {
      const o = k === which ? (open ?? $(pop).classList.contains("hidden")) : false;
      $(pop).classList.toggle("hidden", !o);
      $(chip).setAttribute("aria-expanded", o ? "true" : "false");
    }
    renderTopSummary();
  }
  $("rateChip").onclick = (e) => { e.stopPropagation(); topPop("imu"); };
  $("emgChip").onclick = (e) => { e.stopPropagation(); topPop("emg"); };
  document.addEventListener("click", (e) => {
    if (e.target.closest("[data-open-settings]")) { topPop(null); openDrawer(true); return; }
    if (e.target.closest("[data-open-imu-settings]")) {
      topPop(null); openDrawer(true);
      setTimeout(() => $("imuCard").scrollIntoView({ behavior: "smooth", block: "start" }), 150); return;
    }
    if (e.target.closest("[data-close-pop]") || !e.target.closest(".tbsum")) topPop(null);
  });
  document.addEventListener("keydown", (e) => { if (e.key === "Escape") topPop(null); });
  const setHtml = (id, h) => { const el = $(id); if (el.dataset.h !== h) { el.dataset.h = h; el.innerHTML = h; } };
  const setChip = (id, t, cls) => { const el = $(id); if (el.textContent !== t) el.textContent = t; el.className = "chip mono " + (cls || ""); };
  function renderTopSummary() {
    if (!S) return;
    const l = S.link || {}, conn = !!l.connected, E = S.expected_hz || 100, inf = S.info || {}, pods = S.pods || [];
    // IMU: sensors sending / expected · frames per second · link
    const okN = pods.filter((p) => p.ok).length, n = pods.length;
    const via = kindName(l.kind);
    let cls = "";
    if (imuOff()) cls = "";
    else if (!conn) cls = l.want ? "bad" : "";
    else if (n && okN < n) cls = "bad";
    else cls = S.rate_hz > 0.9 * E ? "good" : S.rate_hz > 0.5 * E ? "warn" : "bad";
    setChip("rateChip", imuOff() ? "IMU off" : conn ? `IMU ${n ? `${okN}/${n}` : "?"} · ${S.rate_hz.toFixed(0)} Hz · ${via}` : (l.want ? "IMU no link" : "IMU —"), cls);
    if (!$("imuPop").classList.contains("hidden") && imuOff()) {
      const rows = [["Record IMU", "off"], ["Trials record", offKinds() ? `${offKinds()} only` : "nothing: EMG and video are off too"],
        ["Board", "not connected, checked or recorded"]];
      setHtml("imuPop", `<div class="rstmenu-h"><b>IMU set</b><span class="pill">IMU off</span><span class="spacer"></span>` +
        `<button class="btn small ghost" type="button" data-open-imu-settings>Settings ›</button></div>` +
        `<table class="kvt">${rows.map(([k, v]) => `<tr><th>${k}</th><td class="mono">${esc(v)}</td></tr>`).join("")}</table>`);
    } else if (!$("imuPop").classList.contains("hidden")) {
      const us = +inf.extras_us, every = !!(S.settings && S.settings.record_extras);
      const br = S.bridge;
      const rows = [
        ["Link", !conn ? (l.want ? `no link · retrying ${l.want[1]}` : "not connected") : l.kind === "usb" ? `USB · ${l.addr || ""}`
          : l.kind === "dongle" ? `Dongle · ${S.dongle && S.dongle.link === "1" ? `${S.dongle.peer} · ${S.dongle.rssi} dBm` : "no radio link"}`
          : `WiFi · ${br ? `${br.name} · ${br.mode === "ap" ? "own network" : br.ssid || ""}${+br.rssi ? ` · ${br.rssi} dBm` : ""}` : l.addr || ""}`],
        ["Frames", conn ? `${S.rate_hz.toFixed(1)} / ${E.toFixed(0)} Hz at the PC` : "—"],
        ["Quaternions", "game rotation vector, every frame"],
        ["Accel + gyro", us ? `${(1e6 / us).toFixed(0)} Hz · ${S.extras ? "streaming" : every ? "on in trials" : "jig trials only"}`
          : every ? "on in trials" : "jig trials only"],
        ["Firmware", inf.fw ? `${inf.fw} ${inf.ver || ""}` : "—"],
      ];
      const sens = pods.length ? `<table class="kvt mono"><tr><th>IMU</th><th>State</th><th>Rate</th></tr>` + pods.map((p) => {
        const good = p.ok && (p.hz == null || p.hz > 0.9 * E);
        return `<tr><td>${esc(p.name)}</td><td class="${good ? "good" : p.ok ? "warn" : "bad"}">${p.ok ? "sending" : "not OK"}</td>` +
          `<td>${p.hz != null ? p.hz.toFixed(0) + " Hz" : "—"}</td></tr>`;
      }).join("") + "</table>" : `<p class="cap">No IMU report yet.</p>`;
      setHtml("imuPop", `<div class="rstmenu-h"><b>IMU set</b><span class="pill ${cls}">${esc($("rateChip").textContent)}</span><span class="spacer"></span>` +
        `<a href="#connect" data-close-pop>Connection check ›</a></div>` +
        `<table class="kvt">${rows.map(([k, v]) => `<tr><th>${k}</th><td class="mono">${esc(v)}</td></tr>`).join("")}</table>` +
        `<h4>Sensors</h4>${sens}`);
    }
    // EMG: active / paired sensors · EMG rate · IMU (accelerometer / gyroscope) of the Trigno sensors on / off
    const m = S.emg;
    if (!m) { setChip("emgChip", "EMG —", ""); return; }
    const c = m.cfg || {}, paired = (m.sensors || []).filter((x) => x.paired), act = paired.filter((x) => x.active);
    const imuOn = paired.filter((x) => +x.aux_channels > 0).length, r = m.rates || {};
    const imuTxt = !paired.length ? "" : imuOn === paired.length ? "IMU on" : imuOn ? `IMU ${imuOn}/${paired.length}` : "IMU off";
    let et, ec;
    if (!c.enabled && !m.connected && !m.busy) { et = "EMG off"; ec = ""; }
    else if (m.busy) { et = m.busy_text ? "EMG starting utility…" : "EMG connecting…"; ec = "warn"; }
    else if (!m.connected) { et = "EMG not connected"; ec = "bad"; }
    else if (!paired.length) { et = "EMG no sensors"; ec = "bad"; }
    else {
      et = `${m.streaming ? "REC · " : ""}EMG ${act.length}/${paired.length} · ${r.emg_hz ? (+r.emg_hz).toFixed(0) : "?"} Hz` + (imuTxt ? ` · ${imuTxt}` : "");
      ec = !act.length ? "bad" : act.length < paired.length ? "warn" : "good";
    }
    setChip("emgChip", et, ec);
    if (!$("emgPop").classList.contains("hidden")) {
      const names = c.names || {}, modes = new Map((m.avanti_modes || []).map(([k, t]) => [String(k), t]));
      const rows = [
        ["Record EMG", c.enabled ? (c.require ? "on · required" : "on") : "off"],
        ["Trigno SDK", m.connected ? `${c.host || "127.0.0.1"} · ${m.version || ""}` : m.error || "not connected"],
        ["Base", m.connected ? [m.base.serial, m.base.firmware].filter(Boolean).join(" · ") : "—"],
        ["EMG rate", m.connected ? `${r.emg_hz ?? "?"} Hz EMG · ${r.aux_hz ?? "?"} Hz AUX · ${c.rate_mode === "native" ? "sensors' own rate" : "fixed, resampled"}` : "—"],
        ["Files", `${c.file_name || "emg"}.csv${c.save_aux !== false ? " + _aux" : ""}${c.save_timing !== false ? " + _timing" : ""} · ${c.columns === "all" ? "all 16 slots" : "active sensors"}`],
      ];
      const sens = paired.length ? `<table class="kvt mono"><tr><th>Sensor</th><th>Mode</th><th>Native rates</th><th>State</th></tr>` + paired.map((x) =>
        `<tr><td>${x.slot} · ${esc(names[x.slot] || `S${x.slot}`)}</td><td>${esc(x.mode ?? "")}${modes.has(String(x.mode)) ? ` · ${esc(modes.get(String(x.mode)))}` : ""}</td>` +
        `<td>${esc(emgRates(x)) || "—"}</td><td class="${x.active ? "good" : "bad"}">${x.active ? "active" : "not active"}</td></tr>`).join("") + "</table>"
        : `<p class="cap">${m.connected ? "No sensor paired." : "Connect to list the sensors."}</p>`;
      setHtml("emgPop", `<div class="rstmenu-h"><b>Delsys EMG</b><span class="pill ${ec}">${esc(et)}</span><span class="spacer"></span>` +
        `<button class="btn small ghost" type="button" data-open-settings>Settings ›</button></div>` +
        `<table class="kvt">${rows.map(([k, v]) => `<tr><th>${k}</th><td class="mono">${esc(v)}</td></tr>`).join("")}</table>` +
        `<h4>Sensors</h4>${sens}`);
    }
  }
  function renderStatus() {
    const l = S.link || {}, conn = !!l.connected, br = S.bridge, b = S.board || {}, E = S.expected_hz || 100;
    const off = imuOff();
    if (document.body.classList.contains("imu-off") !== off) {
      document.body.classList.toggle("imu-off", off);
      try { localStorage.setItem("imuwl.imuoff", off ? "1" : "0"); } catch { /* private mode */ }   // flownav.js, every page
      if (window.FlowNav && FlowNav.redraw) FlowNav.redraw();
      spineApply();
      setTimeout(() => window.dispatchEvent(new Event("resize")), 0);
    }
    $("connDot").className = "dot " + (off ? "" : conn ? (S.rate_hz > 0.9 * E ? "on" : "wait") : l.want ? "wait" : "");
    $("connText").textContent = off ? "IMU off" : conn ? S.port : l.want ? `Reconnecting to ${l.want[1]}…` : "No board";
    $("connChip").title = $("connText").textContent;
    const dgl = l.kind === "dongle", dg = dgl ? S.dongle : null, radioUp = !!(dg && dg.link === "1");
    const r = !conn ? 0 : dgl ? (radioUp ? +dg.rssi : 0) : br ? +br.rssi : 0;   // not connected: no signal chip
    $("rssiChip").classList.toggle("hidden", !(conn && r));
    renderDongle();
    const wl = $("stWifi").querySelector("small"), wt = dgl ? "Radio" : "WiFi";
    if (wl && wl.textContent !== wt) wl.textContent = wt;
    if (r) { $("rssiChip").textContent = `${dgl ? "Radio" : "WiFi"} ${r} dBm`; $("rssiChip").className = "chip mono " + (r > -65 ? "good" : r > -78 ? "warn" : "bad"); }
    renderTopSummary();
    if (off) tile("stWifi", "", "Off", "IMU recording off");
    else if (!conn) tile("stWifi", l.want ? "bad" : "", l.want ? "No link" : "Not connected", l.want ? `retrying ${l.want[1]}` : "step 1 · Connect");
    else if (l.kind === "usb") tile("stWifi", "ok", "USB", l.addr);
    else if (dgl) tile("stWifi", !radioUp ? "bad" : r && r <= -78 ? "warn" : "ok", !radioUp ? "No radio" : r ? `${r} dBm` : "OK", radioUp ? `dongle · ${dg.peer}` : "dongle · no bridge linked");
    else tile("stWifi", r && r <= -75 ? "warn" : "ok", r ? `${r} dBm` : "OK", br ? `${br.name} · ${br.mode === "ap" ? "own network" : br.ssid}` : l.addr);
    const C = S.conn || {}, pongOk = C.pong_age_s != null && C.pong_age_s < 5;
    if (off) tile("stLink", "", "Off", "IMU recording off");
    else if (!conn) tile("stLink", "", "—", "Teensy ↔ XIAO");
    else if (S.rate_hz < 1) tile("stLink", "bad", "No frames", "check Teensy power and TX2 → D7");
    else if (l.kind !== "usb" && !pongOk && (C.ping_unanswered || 0) >= 2) tile("stLink", "bad", "No commands", "XIAO D6 → Teensy RX2");
    else tile("stLink", S.rate_hz > 0.9 * E ? "ok live" : "warn", `${S.rate_hz.toFixed(0)} Hz`, `${(S.info && S.info.fw) || "board"} · frame ${b.frame || "—"}`);
    const okN = S.pods.filter((p) => p.ok).length, bad = S.pods.filter((p) => !p.ok).map((p) => p.name);
    if (off) tile("stImu", "", "Off", "trials without IMU");
    else if (!conn || !S.pods.length) tile("stImu", "", "—", "no data");
    else tile("stImu", okN === S.pods.length ? "ok" : okN ? "warn" : "bad", `${okN} / ${S.pods.length} OK`, bad.length ? "no data: " + bad.join(" ") : "all streaming");
    if (off) tile("stSd", "", "Off", "IMU recording off");
    else if (!conn || !b.sd) tile("stSd", "", "—", "Teensy SD card");
    else if (b.sd === "ok") tile("stSd", +b.ovr ? "warn" : "ok", S.rec ? "Recording" : "Ready", S.rec ? (S.rec.sd_file || b.file) : `${b.free_mb} MB free`);
    else tile("stSd", "bad", "No card", "PC copy only");
    const bn = [];
    if (S.stop_pending) bn.push(["warn", "Stop was pressed while the link was down: the board is told to stop as soon as it is back."]);
    if (off && !S.rec && !offKinds()) bn.push(["warn", "IMU recording, EMG and video are all off: there is nothing to record. Turn one on in Settings."]);
    if (!S.rec && b.rec === "1" && conn) bn.push(["warn", "The board is recording without this GUI (left from before).", "Stop board"]);
    if (S.rec && !conn && S.rec.imu !== false) bn.push(["bad", "Link lost — the Teensy keeps recording to its SD card. Reconnecting…"]);
    const st = S.spine_cal_stale || [];                 // IMUs restarted after the participant's spine calibration
    if (st.join() !== CAL_STALE.join()) { CAL_STALE = st; renderCal(); }
    // Only read the new calibration here. Re-selecting this page's participant on every revision made two open GUI pages
    // on different participants take turns forever (each select is a new revision), so the calibration flickered.
    if (S.spine_cal_rev != null && calRev !== S.spine_cal_rev) { calRev = S.spine_cal_rev; if (calRev > 1) readSpineCal(); }
    const jl = ((S.spine_cal_jig_lost || {}).imus || []).join();
    if (jl !== CAL_JIGLOST.join()) { CAL_JIGLOST = jl ? jl.split(",") : []; renderCal(); }
    renderAutoRezero(S.rezero || {});
    renderHeading();
    renderRecRezero();
    const html = bn.map(([c, t, x]) => `<div class="banner ${c}">${esc(t)}${x ? `<button class="btn small" data-b="${esc(x)}">${esc(x)}</button>` : ""}</div>`).join("");
    if ($("banners").dataset.h !== html) {
      $("banners").innerHTML = html; $("banners").dataset.h = html;
      for (const x of $("banners").querySelectorAll("[data-b]")) x.onclick = () => tryApi("/api/stop", {});
    }
    renderLinkTables();
    renderGopro();
    renderEmg();
    renderEmgView();
    renderImuCard();
    renderReset();
    renderRestarts();
    renderTransport();
    renderPods();
    renderJigRec(); renderCalRec();
    if (window.connRender) window.connRender(S, { api, toast });
  }

  // ---------------- settings drawer (as in the IMU DAQ GUI): GoPro cameras, IMU recording ----------------
  function openDrawer(open) {
    $("drawer").classList.toggle("open", open);
    $("drawer").setAttribute("aria-hidden", String(!open));
    $("scrim").classList.toggle("hidden", !open);
    if (open) $("btnCloseDrawer").focus();
  }
  $("btnSettings").onclick = () => openDrawer(!$("drawer").classList.contains("open"));
  $("btnCloseDrawer").onclick = () => openDrawer(false);
  $("scrim").onclick = () => openDrawer(false);
  $("linkSettings").onclick = (e) => { e.preventDefault(); openDrawer(true); };
  $("linkConnCheck").onclick = () => openDrawer(false);
  document.addEventListener("keydown", (e) => { if (e.key === "Escape" && $("drawer").classList.contains("open")) openDrawer(false); });
  $("btnImuRestart").onclick = () => tryApi("/api/command", { cmd: "r" }).then((j) => j && toast("Restarting the IMUs…"));
  $("optImu").addEventListener("change", async () => {
    const on = $("optImu").checked;
    const j = await tryApi("/api/settings", { record_imu: on });
    if (!j) { $("optImu").checked = !on; return; }
    toast(on ? "IMU recording on: connecting to the board…" : "IMU recording off: trials record EMG / video only");
  });
  function renderImuCard() {
    const conn = S.link && S.link.connected, inf = S.info || {}, E = S.expected_hz || 100;
    const off = imuOff(), lock = !!S.rec || S.state === "starting" || S.state === "stopping";
    const known = "record_imu" in S.settings;        // missing: the server still runs older code (restart it)
    if (document.activeElement !== $("optImu")) $("optImu").checked = !off;
    $("optImu").disabled = lock || !known;
    $("optImu").parentElement.title = known ? "Record the IMU set in each trial. Off: trials record EMG and / or video only; the board is not connected, checked, calibrated or recorded (no imu.csv in the trial folder)"
      : "The server runs older code that does not know this option: close the IMU Wireless server window and open IMU Record again.";
    $("imuOffCap").hidden = !off;
    for (const id of ["optFill", "optAuto", "optRezero"]) $(id).disabled = off;
    const beepKnown = "beep" in S.settings;          // missing: the server still runs older code (restart it)
    if (document.activeElement !== $("optBeep")) $("optBeep").checked = beepKnown && S.settings.beep !== false;
    $("optBeep").disabled = !beepKnown;
    if (off) $("optExtras").disabled = true;
    const set = (id, t, cls) => { const el = $(id); if (el.textContent !== t) el.textContent = t; el.className = cls || ""; };
    set("imuRate", conn ? `${S.rate_hz.toFixed(0)} / ${E.toFixed(0)} Hz` : "—", !conn ? "" : S.rate_hz > 0.9 * E ? "good" : "warn");
    // The board streams accelerometer + gyroscope only during a recording (switched on at Start, off after Stop).
    // Firmware 2.2 reports their interval (extras_us); older firmware runs them at the frame rate and slows the quaternions.
    const us = +inf.extras_us, every = !!(S.settings && S.settings.record_extras);
    const when = S.extras ? "streaming" : every ? "on in trials" : "jig trials only";
    if (!conn) set("imuExtras", "—");
    else if (!us && inf.fw) set("imuExtras", `${when} · fw ${inf.ver || "?"}: reflash 2.2`, "warn");
    else set("imuExtras", us ? `${(1e6 / us).toFixed(0)} Hz · ${when}` : when);
    $("imuExtras").title = !us && inf.fw ? "This firmware does not set the accelerometer / gyroscope interval: they run at the frame rate and "
      + "slow the quaternions to ~64 Hz with six IMUs. Upload teensy_imu_wifi 2.2." : "";
    set("imuFw", inf.fw ? `${inf.fw} ${inf.ver || ""}` : "—", "ellip");
    {                                                // magnetometer comparison (server "mag"; missing = older server code)
      const M = S.mag, sel = $("optMag"), want = M ? M.want_hz : 0;
      if (document.activeElement !== sel) sel.value = String(want || 0);
      sel.disabled = !M || lock || off || (conn && !M.supported && !want);
      const accs = M && M.imus ? Object.values(M.imus).map((v) => v.mag_acc) : [];
      const rv = M && M.rv_hz ? Object.values(M.rv_hz).map(Number).filter((v) => v > 0) : [];
      if (!M) set("imuMag", "restart the server", "warn");
      else if (!conn) set("imuMag", want ? `${want} Hz when connected` : "off");
      else if (!M.supported) set("imuMag", want ? "needs firmware 2.5" : "off · firmware 2.5 needed", want ? "warn" : "");
      else if (!M.hz) set("imuMag", want ? "switching on…" : "off", want ? "warn" : "");
      else set("imuMag", `${rv.length ? Math.min(...rv).toFixed(0) : M.hz.toFixed(0)} Hz` + (accs.length ? ` · accuracy ${Math.min(...accs)}/3` : ""),
        accs.length && Math.min(...accs) < 2 ? "warn" : "good");
      $("imuMag").title = "Rotation vector rate reached (lowest IMU) and the lowest magnetometer calibration status the BNO085s report (0 unreliable, 1 low, 2 medium, 3 high). A low status improves when the sensor is turned about all three axes.";
      $("magState").textContent = !M || !conn ? "" : !M.supported ? "Teensy firmware older than 2.5" : M.hz && S.rate_hz < 0.9 * E ? "frames below the frame rate: use a lower rate" : "";
      $("magState").className = "hint" + ($("magState").textContent ? " warn" : "");
    }
    const okN = S.pods.filter((p) => p.ok).length;
    set("imuOk", conn && S.pods.length ? `${okN} / ${S.pods.length}` : "—", !conn || !S.pods.length ? "" : okN === S.pods.length ? "good" : "bad");
    $("btnImuRestart").disabled = !conn || !!S.rec || off;
    $("imuHint").textContent = off ? "off" : conn ? (S.port || "") : "no board";
  }
  // ---------------- Delsys EMG (Trigno SDK, delsys.py) ----------------
  const emgCfg = (extra) => tryApi("/api/emg", Object.assign({ enabled: $("emgEnabled").checked, require: $("emgRequire").checked }, extra || {}));
  for (const id of ["emgEnabled", "emgRequire"]) $(id).addEventListener("change", () => emgCfg());
  $("emgHost").addEventListener("change", () => emgCfg({ host: $("emgHost").value.trim() || "127.0.0.1" }));
  $("btnEmgConnect").onclick = async () => {
    setTxt("btnEmgConnect", "Connecting…"); $("btnEmgConnect").disabled = true;
    const j = await tryApi("/api/emg/action", { action: "connect" });
    if (j) toast("Connected to the Trigno SDK");
  };
  $("btnEmgDisconnect").onclick = () => tryApi("/api/emg/action", { action: "disconnect" });
  $("btnEmgRestart").onclick = async () => {
    $("btnEmgRestart").disabled = true;
    const j = await tryApi("/api/emg/action", { action: "restart_tcu" });
    if (j) toast("Trigno Control Utility restarted and connected");
  };
  $("emgTcuAuto").addEventListener("change", () => emgCfg({ tcu_auto: $("emgTcuAuto").checked }));
  $("emgTcuPath").addEventListener("change", async () => {
    const j = await emgCfg({ tcu_path: $("emgTcuPath").value.trim() });
    if (!j) $("emgTcuPath").value = (S.emg && S.emg.cfg.tcu_path) || "";
  });
  $("emgFile").addEventListener("change", async () => {
    const j = await emgCfg({ file_name: $("emgFile").value.trim() || "emg" });
    if (!j) $("emgFile").value = (S.emg && S.emg.cfg.file_name) || "emg";   // refused: back to the saved pattern
  });
  $("emgFile").addEventListener("input", () => emgPreview());
  $("emgColumns").addEventListener("change", () => emgCfg({ columns: $("emgColumns").value }));
  for (const id of ["emgSaveAux", "emgSaveTiming"])
    $(id).addEventListener("change", () => emgCfg({ save_aux: $("emgSaveAux").checked, save_timing: $("emgSaveTiming").checked }));
  function emgPreview() {                          // the next trial's EMG file names, from the "saved to" path
    const pat = $("emgFile").value.trim() || "emg";
    const m = ($("takePath").textContent || "").match(/([^/\\]+)[/\\]([^/\\]+)[/\\]([^/\\]+)[/\\]?\s*$/);
    const trial = m ? m[3] : "sub01_task_trial01", tm = trial.match(/^(.*?)_(.*)_trial(\d+)$/);
    const f = { trial, subject: tm ? tm[1] : "sub01", task: tm ? tm[2] : "task", date: m ? m[1] : "", trialno: tm ? tm[3].padStart(2, "0") : "01" };
    let base = pat, bad = false;
    base = pat.replace(/\{(\w+)\}/g, (x, k) => (k in f ? f[k] : (bad = true, x)));
    bad = bad || /[{}]/.test(base) || !/^[A-Za-z0-9_.-]+$/.test(base);
    const aux = $("emgSaveAux").checked, tim = $("emgSaveTiming").checked;
    const t = bad ? "Not usable: fields {trial} {subject} {task} {date} {trialno}; letters, digits, _ - . only"
      : `Next trial: ${base}.csv${aux ? ` · ${base}_aux.csv` : ""}${tim ? ` · ${base}_timing.csv` : ""} · emg.json`;
    setTxt("emgFilePreview", t);
    $("emgFilePreview").className = "cap mono" + (bad ? " warn" : "");
  }
  $("emgList").addEventListener("change", (e) => {
    const inp = e.target.closest("input[data-slot]");
    if (!inp) return;
    const names = {};
    for (const x of $("emgList").querySelectorAll("input[data-slot]")) if (x.value.trim()) names[x.dataset.slot] = x.value.trim();
    emgCfg({ names });
  });
  function emgRates(s) {                            // "1925.9 Hz V · 3 × 148.1 Hz g" from SENSOR n CHANNEL k RATE? / UNITS?
    const g = [];
    for (const c of s.channels || []) {
      if (!c.rate_hz) continue;
      const k = `${(+c.rate_hz).toFixed(1)} Hz ${c.units || ""}`.trim(), x = g.find((y) => y.k === k);
      if (x) x.n++; else g.push({ k, n: 1 });
    }
    return g.map((x) => (x.n > 1 ? `${x.n} × ` : "") + x.k).join(" · ");
  }
  function emgModeSel(s, modes) {                  // Avanti modes (guide table 7.1) + the sensor's current mode
    const cur = String(s.mode ?? "").trim(), list = s.type === "O" ? modes.slice() : [];
    if (cur !== "" && !list.some(([n]) => String(n) === cur)) list.push([cur, s.type === "O" ? "other mode" : `type ${s.type || "?"}`]);
    if (!list.length) return "";
    return `<select class="emgmode" data-mode="${s.slot}" title="Sensor mode (SENSOR ${s.slot} SETMODE): sets its EMG and accelerometer / gyroscope rates" aria-label="Mode of sensor ${s.slot}">` +
      list.map(([n, t]) => `<option value="${n}"${String(n) === cur ? " selected" : ""}>${n} · ${esc(t)}</option>`).join("") + "</select>";
  }
  $("emgList").addEventListener("change", async (e) => {
    const imu = e.target.closest("input[data-imu]");
    if (imu) {
      imu.disabled = true;
      const j = await tryApi("/api/emg/mode", { slot: +imu.dataset.imu, imu: imu.checked });
      if (j) toast(`Sensor ${imu.dataset.imu}: IMU ${imu.checked ? "on" : "off (EMG only)"}`);
      $("emgList").dataset.sig = "";
      return;
    }
    const sel = e.target.closest("select[data-mode]");
    if (!sel) return;
    sel.disabled = true;
    const j = await tryApi("/api/emg/mode", { slot: +sel.dataset.mode, mode: +sel.value });
    if (j) toast(`Sensor ${sel.dataset.mode}: mode ${sel.value}`);
    $("emgList").dataset.sig = "";               // redraw with the rates the utility reports now
  });
  // Exclude a slot that is paired on the base but not used (e.g. an old pairing): it is then not expected anywhere
  // (connection check, counts, files). Include brings it back. Saved in settings.json (delsys.exclude).
  $("emgList").addEventListener("click", async (e) => {
    const b = e.target.closest("button[data-excl]");
    if (!b) return;
    b.disabled = true;
    const on = b.dataset.on === "1", slot = +b.dataset.excl;
    const j = await tryApi("/api/emg/exclude", { slot, exclude: on });
    if (j) toast(on ? `Sensor ${slot} excluded: no longer expected or recorded` : `Sensor ${slot} included again`);
    $("emgList").dataset.sig = "";
  });
  $("emgRateMode").addEventListener("change", () => emgCfg({ rate_mode: $("emgRateMode").value }));
  function renderEmg() {
    const m = S.emg;
    if (!m) return;
    const cfg = m.cfg || {}, st = S.state, lock = !!S.rec || st === "starting" || st === "stopping";
    for (const [id, k] of [["emgEnabled", "enabled"], ["emgRequire", "require"]]) {
      if (document.activeElement !== $(id)) $(id).checked = !!cfg[k];
      $(id).disabled = lock;
    }
    if (document.activeElement !== $("emgHost")) $("emgHost").value = cfg.host || "";
    $("emgHost").disabled = lock;
    if (document.activeElement !== $("emgFile")) $("emgFile").value = cfg.file_name || "emg";
    if (document.activeElement !== $("emgColumns")) $("emgColumns").value = cfg.columns || "active";
    for (const [id, k] of [["emgSaveAux", "save_aux"], ["emgSaveTiming", "save_timing"]])
      if (document.activeElement !== $(id)) $(id).checked = cfg[k] !== false;
    for (const id of ["emgFile", "emgColumns", "emgSaveAux", "emgSaveTiming"]) $(id).disabled = lock;
    if (document.activeElement !== $("emgTcuAuto")) $("emgTcuAuto").checked = cfg.tcu_auto !== false;
    if (document.activeElement !== $("emgTcuPath")) $("emgTcuPath").value = cfg.tcu_path || "";
    $("emgTcuAuto").disabled = $("emgTcuPath").disabled = lock;
    if (document.activeElement !== $("emgRateMode")) $("emgRateMode").value = cfg.rate_mode || "fixed";
    $("emgRateMode").disabled = lock || m.running;
    $("emgTcuMissing").hidden = m.tcu_found !== false || cfg.tcu_auto === false || !/^(127\.0\.0\.1|localhost|::1)$/i.test(cfg.host || "127.0.0.1");
    emgPreview();
    $("btnEmgConnect").disabled = lock || m.busy;
    if (!m.busy) setTxt("btnEmgConnect", m.connected ? "Reconnect" : "Connect");
    else setTxt("btnEmgConnect", m.busy_text ? (/^Restart/.test(m.busy_text) ? "Restarting TCU…" : "Starting TCU…") : "Connecting…");
    $("btnEmgDisconnect").disabled = lock || !m.connected;
    $("btnEmgRestart").disabled = lock || m.busy || m.streaming || m.tcu_found === false || !/^(127\.0\.0\.1|localhost|::1)$/i.test(cfg.host || "127.0.0.1");
    const live = m.live || {}, r = m.rates || {};
    const rate = (v, nom) => v == null ? (nom ? `${nom} Hz` : "—") : `${v.toFixed(0)} / ${nom || "?"} Hz`;
    const set = (id, t, cls) => { const el = $(id); if (el.textContent !== t) el.textContent = t; el.className = cls || ""; };
    set("emgRateEmg", m.connected ? rate(m.streaming ? live.emg_hz : null, r.emg_hz) : "—");
    set("emgRateAux", m.connected ? rate(m.streaming ? live.aux_hz : null, r.aux_hz) : "—");
    set("emgBase", m.connected ? [m.base.serial, m.base.firmware].filter(Boolean).join(" · ") : "—", "ellip");
    set("emgVer", m.connected ? (m.version || "?") : "—", "ellip");
    $("emgHint").textContent = m.connected ? `Trigno SDK · ${cfg.host}` : "Trigno SDK";
    const names = cfg.names || {}, act = (m.sensors || []).filter((s) => s.paired);
    // excluded slots (settings): listed under the sensors in use, with what the base says about them, to include again
    const exSeen = (m.sensors || []).filter((s) => s.excluded);
    const excl = (cfg.exclude || []).map((n) => exSeen.find((s) => s.slot === n) || { slot: n, excluded: true, unseen: true });
    const exRows = excl.map((s) => `<div class="camrow excl" title="Excluded: not expected in the connection check, not counted, not recorded"><i></i><b>Slot ${s.slot}</b>` +
      `<span>excluded${!m.connected ? "" : s.unseen ? " · not paired on the base" : ` · on the base: paired, ${s.base_active ? "active" : "not active"}`}</span>` +
      `<button class="btn small ghost emgexcl" data-excl="${s.slot}" data-on="0" title="Use this sensor again">Include</button></div>`).join("");
    const sig = JSON.stringify([m.connected, act.map((s) => [s.slot, s.active, s.type, s.mode, s.channels]), excl.map((s) => [s.slot, s.base_active, s.unseen])]);
    const box = $("emgList");
    if (box.dataset.sig !== sig || !box.contains(document.activeElement)) {
      if (box.dataset.sig !== sig) {
        box.dataset.sig = sig;
        box.innerHTML = !m.connected ? `<div class="camrow ${m.error ? "bad" : ""}"><i></i><span>${esc(m.error || "Not connected: start the Trigno Control Utility, then Connect")}</span></div>`
          : !act.length ? `<div class="camrow warn"><i></i><span>${excl.length ? "Every paired sensor is excluded: include one below, or pair the sensors in the Trigno Control Utility" : "No sensor paired: pair them in the Trigno Control Utility, then Reconnect"}</span></div>`
          : act.map((s) => `<div class="camrow ${s.active ? "ok" : "warn"}" title="type ${esc(s.type || "?")} · ${esc(s.mode || "")} · EMG ch ${esc(s.emg_channels || "?")} · AUX ch ${esc(s.aux_channels || "?")}">` +
              `<i></i><b>Slot ${s.slot}</b><input class="emgname" data-slot="${s.slot}" maxlength="16" placeholder="S${s.slot}" aria-label="Name of sensor ${s.slot}" value="${esc(names[s.slot] || "")}">` +
              `<span>${s.active ? "active" : "not active"}</span>` + `<button class="btn small ghost emgexcl" data-excl="${s.slot}" data-on="1" title="Not using this sensor (for example an old pairing left on the base)? Excluded sensors are not expected in the connection check, not counted and not recorded. Include brings it back.">Exclude</button>` +
              `${emgModeSel(s, m.avanti_modes || [])}${s.type === "O" ? `<label class="switch emgimu" title="Off: EMG only (mode 40, 2148 Hz, no accelerometer / gyroscope channels). On: the sensor's last IMU mode again"><input type="checkbox" data-imu="${s.slot}"${+s.aux_channels > 0 ? " checked" : ""}><span></span> IMU</label>` : ""}<span class="emgrates mono">${esc(emgRates(s))}</span></div>`).join("");
        box.insertAdjacentHTML("beforeend", exRows);
      }
      for (const x of box.querySelectorAll("input[data-slot], select[data-mode], input[data-imu]")) x.disabled = lock || m.running || m.busy;
      for (const x of box.querySelectorAll("button[data-excl]")) x.disabled = lock || m.busy || m.streaming;
    }
    // status tile
    const nAct = act.filter((s) => s.active).length;
    if (!cfg.enabled) tile("stEmg", "", "Off", "trials without EMG");
    else if (m.busy) tile("stEmg", "warn", m.busy_text ? "Starting utility…" : "Connecting…", "Trigno SDK");
    else if (!m.connected) tile("stEmg", m.error ? "bad" : "warn", "Not connected", m.error ? "SDK not found: Settings → Delsys EMG" : "Settings → Delsys EMG → Connect");
    else if (!nAct) tile("stEmg", "bad", "No sensors", "pair in Trigno Control Utility");
    else if (m.streaming) tile("stEmg", "ok live", "REC", `${nAct} sensors · ${live.emg_hz != null ? live.emg_hz.toFixed(0) : "…"} Hz`);
    else tile("stEmg", "ok", "Ready", `${nAct} sensors · ${r.emg_hz || "?"} Hz`);
  }
  $("btnGpRead").onclick = () => tryApi("/api/gopro/action", { action: "settings" });
  $("btnGpApply").onclick = async () => {
    const values = {};
    for (const sel of $("gpVideo").querySelectorAll("select")) values[sel.dataset.sid] = +sel.value;
    const j = await tryApi("/api/gopro/video", { values });
    if (j) { for (const sel of $("gpVideo").querySelectorAll("select")) delete sel.dataset.dirty; toast("Applying camera settings…"); }
  };
  $("btnGpRescan").onclick = async () => { if (await tryApi("/api/gopro/action", { action: "connect" })) toast("Looking for cameras on USB…"); };
  $("btnGpDisconnect").onclick = async () => { if (await tryApi("/api/gopro/action", { action: "disconnect" })) toast("Disconnecting cameras…"); };
  for (const id of ["gpEnabled", "gpDownload", "gpRequire"])
    $(id).addEventListener("change", () => tryApi("/api/gopro", { enabled: $("gpEnabled").checked,
      download: $("gpDownload").checked, require: $("gpRequire").checked }));
  const setTxt = (id, t) => { const el = $(id); if (el.textContent !== t) el.textContent = t; };
  function renderGopro() {                         // ported from the IMU DAQ GUI (applyGopro / applyGpVideo), USB only
    const g = S.gopro;
    if (!g) return;
    const cfg = g.cfg || {}, cams = g.cams || [], st = S.state;
    const lock = !!S.rec || st === "starting" || st === "stopping";
    for (const [id, k] of [["gpEnabled", "enabled"], ["gpDownload", "download"], ["gpRequire", "require"]]) {
      if (document.activeElement !== $(id)) $(id).checked = !!cfg[k];
      $(id).disabled = lock;
    }
    $("btnGpRescan").disabled = lock || !cfg.enabled || !!g.action;
    $("btnGpDisconnect").disabled = lock || !!g.action || (!g.connected && !cams.length);
    setTxt("btnGpRescan", g.action === "connect" ? "Connecting…" : g.connected ? "Rescan" : "Connect");
    // video settings: one select per setting; per-camera current values under it
    const v = g.video || { settings: [], errors: {} }, box = $("gpVideo");
    const names = cams.filter((c) => c.online).map((c) => c.name);
    const sig = v.settings.map((x) => x.id + ":" + x.options.map((o) => o.v).join(",")).join("|");
    if (box.dataset.sig !== sig) {
      box.dataset.sig = sig;
      box.innerHTML = v.settings.map((x) => `<label>${esc(x.name)}<select data-sid="${x.id}">` +
        x.options.map((o) => `<option value="${o.v}">${esc(o.label)}</option>`).join("") +
        `</select><span class="gpcur" data-cur="${x.id}"></span></label>`).join("");
      for (const sel of box.querySelectorAll("select")) sel.addEventListener("change", () => { sel.dataset.dirty = "1"; });
    }
    for (const x of v.settings) {
      const sel = box.querySelector(`select[data-sid="${x.id}"]`), cur = box.querySelector(`[data-cur="${x.id}"]`);
      const vals = names.map((n) => x.current[n]).filter((y) => y != null);
      const same = vals.length && vals.every((y) => y === vals[0]);
      if (!sel.dataset.dirty && document.activeElement !== sel) {
        const want = x.wanted != null ? x.wanted : same ? vals[0] : null;
        if (want != null && [...sel.options].some((o) => +o.value === want)) sel.value = String(want);
      }
      sel.disabled = lock || !!g.action || !names.length;
      const lab = (y) => (x.options.find((o) => o.v === y) || { label: y == null ? "?" : "#" + y }).label;
      cur.textContent = !vals.length ? "" : same ? `now: ${lab(vals[0])}` : "now: " + names.map((n) => `${n} ${lab(x.current[n])}`).join(", ");
      cur.className = "gpcur" + (vals.length && !same ? " warn" : "");
    }
    $("btnGpApply").disabled = $("btnGpRead").disabled = lock || !!g.action || !names.length;
    setTxt("btnGpApply", g.action === "apply" ? "Applying…" : "Apply to all cameras");
    const errs = Object.entries(v.errors || {}).map(([n, e]) => `${n}: ${e}`);
    setTxt("gpVideoNote", !names.length ? "Connect the cameras to change their settings."
      : errs.length ? "Could not read: " + errs.join(" · ")
      : "Frame rates offered depend on the resolution: apply the resolution first, then pick the frame rate.");
    const cell = (c) => {
      const dl = c.download;
      let state, cls;
      if (!c.online) { state = c.error ? "offline" : "connecting"; cls = "bad"; }
      else if (c.encoding) { state = "REC" + (c.video_s ? " " + c.video_s + " s" : ""); cls = "rec"; }
      else if (dl && dl.state === "downloading") { state = "↓ " + (dl.total ? Math.round(100 * dl.done / dl.total) + "%" : (dl.done / 1e6).toFixed(0) + " MB"); cls = "busy"; }
      else if (dl && dl.state === "waiting") { state = "closing file"; cls = "busy"; }
      else if (dl && dl.state === "error") { state = "download failed"; cls = "warn"; }
      else { state = "ready"; cls = "ok"; }
      const bat = c.battery != null ? `${c.battery}%` : "—";
      const sd = c.sd_free_gb != null ? `${c.sd_free_gb} GB` : "—";
      const tip = `${c.model || "GoPro"} · ${c.ip}${c.serial ? " · serial " + c.serial : ""}${c.error ? " · " + c.error : ""}${dl && dl.error ? " · " + dl.error : ""}`;
      return { state, cls, bat, sd, tip };
    };
    let html;
    if (!cfg.enabled) html = `<span class="camnote">Video off (Settings → GoPro cameras)</span>`;
    else if (!g.connected && !cams.length) html = `<span class="camnote warn">Cameras not connected: Settings → GoPro cameras → Connect</span>`;
    else if (!cams.length) html = `<span class="camnote warn">No GoPro found over USB: plug in each camera by USB-C and set USB Connection → GoPro Connect</span>`;
    else html = cams.map((c) => { const x = cell(c);
      return `<span class="cam ${x.cls}" title="${esc(x.tip)}"><i></i><b>${esc(c.name)}</b><span>${esc(x.state)}</span><span class="mono">bat ${x.bat}</span><span class="mono">SD ${x.sd}</span></span>`; }).join("");
    const strip = $("camStrip");
    if (strip.dataset.h !== html) { strip.dataset.h = html; strip.innerHTML = html; }
    const lh = cams.map((c) => { const x = cell(c);
      return `<div class="camrow ${x.cls}" title="${esc(x.tip)}"><i></i><b>${esc(c.name)}</b><span>${esc(c.model || "GoPro")}</span><span class="mono">${esc(c.ip)}</span><span>${esc(x.state)}</span></div>`; }).join("")
      || (g.connected ? `<div class="camrow bad"><i></i><span>No camera found</span></div>`
                      : `<div class="camrow"><i></i><span>Not connected: press Connect</span></div>`);
    if ($("gpList").dataset.h !== lh) { $("gpList").dataset.h = lh; $("gpList").innerHTML = lh; }
    // status tile
    const on = cams.filter((x) => x.online), off = cams.filter((x) => !x.online).map((x) => x.name);
    const low = on.filter((x) => (x.battery != null && x.battery < 20) || (x.sd_free_gb != null && x.sd_free_gb < 5))
      .map((x) => `${x.name} ${x.battery != null && x.battery < 20 ? "battery " + x.battery + "%" : "SD " + x.sd_free_gb + " GB"}`);
    const recN = on.filter((x) => x.encoding).length;
    const bats = on.map((x) => x.battery).filter((x) => x != null), sds = on.map((x) => x.sd_free_gb).filter((x) => x != null);
    const info = ["USB", bats.length ? `min battery ${Math.min(...bats)}%` : "", sds.length ? `SD ≥${Math.min(...sds).toFixed(0)} GB` : ""].filter(Boolean).join(" · ");
    if (!cfg.enabled) tile("stCam", "", "Off", "trials without video");
    else if (g.action) tile("stCam", "warn", g.action === "disconnect" ? "Disconnecting…" : "Connecting…", "USB");
    else if (!g.connected) tile("stCam", "warn", "Not connected", "Settings → GoPro cameras → Connect");
    else if (!cams.length) tile("stCam", "bad", "None found", "plug in USB-C (GoPro Connect)");
    else if (off.length) tile("stCam", "bad", `${on.length} / ${cams.length} on`, `offline: ${off.join(", ")}`);
    else if (recN) tile("stCam", "ok live", `${recN} REC`, info);
    else if (low.length) tile("stCam", "warn", `${on.length} connected`, low.join(" · "));
    else tile("stCam", "ok", `${on.length} connected`, info);
  }

  // ---------------- transport bar ----------------
  let lastToggle = 0, recT0 = null;
  const fmtTc = (s) => { const ms = Math.floor(s * 1000) % 1000, t = Math.floor(s); return [Math.floor(t / 3600), Math.floor(t / 60) % 60, t % 60].map((v) => String(v).padStart(2, "0")).join(":") + "." + String(ms).padStart(3, "0"); };
  function renderTransport() {
    const r = S.rec, conn = S.link && S.link.connected, st = S.state;
    const rec = !!r, busy = ["starting", "stopping", "connecting"].includes(st);
    const off = imuOff(), canRec = off ? !!offKinds() : !!conn;   // IMU off: EMG / video only, no board needed
    $("transport").classList.toggle("rec", rec);
    document.body.classList.toggle("recording", rec || st === "starting" || st === "stopping");
    $("tpMode").className = "tp-mode " + (rec ? "rec" : busy ? "busy" : conn || (off && canRec) ? "idle" : "");
    $("tpMode").querySelector("b").textContent = rec ? "REC" : st === "starting" ? "STARTING" : st === "stopping" ? "SAVING" : off ? (canRec ? "READY" : "IMU OFF") : conn ? "LIVE" : "OFFLINE";
    const jig = rec && r.name.includes("_jigcal_");
    $("tpRec").classList.toggle("on", rec);
    $("tpRec").disabled = (!canRec && !rec) || busy || jig;
    $("tpRec").title = jig ? "A six-face jig recording runs: stop it in step 2"
      : off && !canRec ? "Nothing to record: IMU recording, EMG and video are all off (Settings)"
      : off ? `Start / stop recording (Space) · ${offKinds()} only, IMU recording is off` : "Start / stop recording (Space)";
    $("tpMark").disabled = !rec;
    if (rec && recT0 == null) recT0 = performance.now() - r.elapsed * 1000;
    if (!rec) recT0 = null;
    $("tpFrames").textContent = String(rec ? r.frames : 0).padStart(6, "0");
    $("tpMissing").textContent = rec ? r.missing : "—";
    $("tpMarkers").textContent = rec ? r.markers : "—";
    $("tpData").textContent = off ? (rec && r.imu === false ? "no IMU" : "IMU off") : conn ? `${S.rate_hz.toFixed(0)} Hz` + (rec && r.sd_file ? ` · ${r.sd_file}` : "") : "—";
    for (const id of ["taskSel", "trial", "date", "subject"]) $(id).disabled = rec;
    renderTaskGrid();
    const bd = S.board || {};
    $("stSdLine").textContent = off ? (offKinds() ? `IMU recording off: this trial saves ${offKinds()} only (no imu.csv)` : "IMU recording, EMG and video are all off: nothing to record (Settings)")
      : bd.sd === "ok" ? `SD card: ${rec ? "recording " + (r.sd_file || bd.file) : "ready"} · ${bd.free_mb} MB free${+bd.ovr ? ` · ${bd.ovr} overruns` : ""} · missing frames are filled from it after Stop`
      : bd.sd ? "SD card: none — only the PC copy is saved" : "";
    updateWho();
  }
  (function tick() {                              // the time code runs smoothly between status updates
    $("tpTc").textContent = recT0 != null ? fmtTc((performance.now() - recT0) / 1000) : "00:00:00.000";
    requestAnimationFrame(tick);
  })();
  async function toggleRec() {
    const now = Date.now();
    if (now - lastToggle < 1000) return;          // a second press within 1 s is ignored
    lastToggle = now;
    if (S && S.rec) {
      if (S.rec.name.includes("_jigcal_")) { toast("A six-face jig recording runs: stop it in step 2", true); return; }
      const j = await tryApi("/api/stop", {});
      if (j && j.summary) {
        const s = j.summary;
        if (s.imu_recording === false) toast(`Saved ${s.name}: ${(+s.duration_s || 0).toFixed(1)} s, no IMU` + (s.emg_samples ? ` · ${(s.emg_samples.emg || 0).toLocaleString()} EMG samples` : ""));
        else toast(`Saved ${s.name}: ${s.frames} frames, ${s.missing} missing`, s.missing && !S.settings.auto_fill);
      }
      refreshTrial(); loadFiles();
    } else if (S && !imuOff() && S.board && S.board.rec === "1") {
      await tryApi("/api/stop", {});
    } else {
      const w = who();
      const t = TASKS.find((x) => x.key === taskKey());
      const j = await tryApi("/api/start", { ...w, task: taskKey(), task_name: t ? t.name : taskKey(), trial: +$("trial").value || 1, note: $("notes").value });
      if (j) { toast(`Recording ${j.name}` + (j.imu === false ? " without IMU" : "") + (j.video && j.video.length ? ` + video (${j.video.join(", ")})` : "") + (j.imu === false && j.emg ? " + EMG" : "")); loadFiles(); }
    }
  }
  $("tpRec").onclick = toggleRec;
  async function marker() {
    if (!S || !S.rec) return;
    const j = await tryApi("/api/marker", { text: "marker" });
    if (j) toast(`Marker ${j.n}`);
  }
  $("tpMark").onclick = marker;

  // ---------------- IMU section: one card per IMU (state, angles, 3D board, plot) ----------------
  let WIN = LS.get("win", 10), PLOT = LS.get("plot", "ang");
  const live = {};                                // name -> {q, t[], a[] (rpy deg), acc[], gyr[] (deg/s), el, cube, plot}
  const zero = {};
  for (const b of $("winSeg").querySelectorAll("button")) {
    b.classList.toggle("on", +b.dataset.w === WIN);
    b.onclick = () => { WIN = +b.dataset.w; LS.set("win", WIN); for (const x of $("winSeg").querySelectorAll("button")) x.classList.toggle("on", x === b); };
  }
  for (const b of $("plotSeg").querySelectorAll("button")) {
    b.classList.toggle("on", b.dataset.p === PLOT);
    b.onclick = () => { PLOT = b.dataset.p; LS.set("plot", PLOT); for (const x of $("plotSeg").querySelectorAll("button")) x.classList.toggle("on", x === b); };
  }
  function buildPods() {
    const box = $("pods");
    box.innerHTML = "";
    for (const n of names) {
      const el = $("podTpl").content.firstElementChild.cloneNode(true);
      el.querySelector(".podname").textContent = n;
      box.appendChild(el);
      live[n] = { q: null, t: [], a: [], acc: [], gyr: [], el, cube: el.querySelector(".cube"), plot: el.querySelector(".plot") };
    }
    if (!names.length) box.innerHTML = `<div class="empty">Connect a board to see its IMUs.</div>`;
    sizeCanvases();
  }
  function sizeCanvases() {
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    for (const n of names) {
      const L = live[n]; if (!L) continue;
      for (const c of [L.cube, L.plot]) {
        const w = c.clientWidth, h = c.clientHeight;
        if (w && h && (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr))) { c.width = Math.round(w * dpr); c.height = Math.round(h * dpr); }
      }
    }
  }
  window.addEventListener("resize", sizeCanvases);
  function zeroAll() { for (const n of names) if (live[n] && live[n].q) zero[n] = live[n].q.slice(); toast("IMU display zeroed (recorded data unchanged)"); }
  $("btnZero").onclick = zeroAll;
  $("btnUnzero").onclick = () => { for (const k of Object.keys(zero)) delete zero[k]; toast("IMU display reset"); };
  // What the cards show (3D board, roll / pitch / yaw): the orientation in the jig-aligned frame once the participant
  // has a jig alignment (3a), q_aligned = conj(offset) * q, so boards that are parallel are drawn parallel (the game
  // rotation vector's heading zero differs per IMU). Display only: the recorded quaternions stay raw. "Zero" overrides it.
  let jigOff = null, jigOffRef = "";              // {imu: offset}, set by setJigOff()
  const disp = (n, q) => (zero[n] ? qmul(qconj(zero[n]), q) : jigOff && jigOff[n] ? qmul(qconj(jigOff[n]), q) : q);
  function renderPods() {
    const E = S.expected_hz || 100, diag = (S.conn && S.conn.pod_diag) || {};
    $("sumImu").textContent = S.pods.length ? `${S.pods.filter((p) => p.ok).length}/${S.pods.length} OK · ${S.rate_hz.toFixed(0)} Hz` +
      (Object.keys(zero).length ? " · display zeroed" : jigOff ? ` · jig-aligned (ref ${jigOffRef})` : " · headings not aligned (no jig alignment)") : "";
    for (const p of S.pods) {
      const L = live[p.name]; if (!L) continue;
      const good = p.ok && (p.hz == null || p.hz > 0.9 * E);
      L.el.querySelector(".light").className = "light " + (good ? "ok" : p.ok ? "warn" : "bad");
      L.el.querySelector(".addr").textContent = p.where ? `mux ${p.where[0]} ch${p.where.slice(1)} · 0x${p.addr || "4A"}` : "";
      const ps = L.el.querySelector(".podstate");
      ps.textContent = good ? (p.hz != null ? `${p.hz.toFixed(0)} Hz` : "OK") : p.ok ? "SLOW" : ((diag[p.name] && diag[p.name].state) || "no data").toUpperCase();
      ps.className = "pill podstate " + (good ? "ok" : p.ok ? "warn" : "bad");
      L.el.querySelector(".fresh").textContent = p.fresh_pct != null ? p.fresh_pct.toFixed(0) + "%" : "—";
      L.el.classList.toggle("dim", !p.ok);
      // magnetometer comparison on: the BNO085's magnetometer status, field strength, and the turn about the vertical
      // from this IMU's game rotation vector frame to its rotation vector (magnetic) frame
      const mm = L.el.querySelector(".magm"), m = S.mag && S.mag.imus && S.mag.imus[p.name];
      mm.hidden = !m;
      if (m) {
        const t = `${m.mag_acc}/3 · ${m.field_uT.toFixed(0)} µT` + (m.delta_deg != null ? ` · Δ ${m.delta_deg.toFixed(1)}°` : "");
        const b = mm.querySelector(".magv"); if (b.textContent !== t) b.textContent = t;
        mm.classList.toggle("warn", m.mag_acc < 2);
        mm.title = `Magnetometer calibration status ${m.mag_acc} of 3 (0 unreliable, 1 low, 2 medium, 3 high) · rotation vector status ${m.rv_acc} of 3, ` +
          `the BNO085's own heading accuracy estimate ${m.rv_err_deg.toFixed(1)}° · field strength ${m.field_uT.toFixed(1)} µT ` +
          `(it changes where steel or electronics bend the field) · Δ = heading of the rotation vector (with magnetometer) minus the game rotation vector's; ` +
          `its start value is arbitrary, and it stays constant while both agree.`;
      }
    }
  }
  function onRows(rows) {
    for (const r of rows) {
      const t = r[0] / 1e6, n = names.length, ext = r.length >= 3 + 12 * n;
      for (let k = 0; k < n; k++) {
        const L = live[names[k]]; if (!L) continue;
        const o = 3 + 6 * k; if (r.length < o + 6 || !r[o]) continue;
        L.q = [r[o + 2], r[o + 3], r[o + 4], r[o + 5]];
        L.t.push(t); L.a.push(rpy(disp(names[k], L.q)));
        if (ext) { const e = 3 + 6 * n + 6 * k; L.acc.push(r.slice(e, e + 3)); L.gyr.push(r.slice(e + 3, e + 6).map((v) => v * D)); }
        else { L.acc.push(null); L.gyr.push(null); }
      }
      jigFrame(r, t, ext);
      if (jigCap) for (const nm of Object.keys(jigCap.samples)) if (live[nm].q) jigCap.samples[nm].push(live[nm].q.slice());   // every frame, like the old FRAME_HOOK
    }
    for (const n of names) {
      const L = live[n]; if (!L || !L.t.length) continue;
      const cut = L.t[L.t.length - 1] - 30;
      let i = 0; while (i < L.t.length && L.t[i] < cut) i++;
      if (i) { L.t.splice(0, i); L.a.splice(0, i); L.acc.splice(0, i); L.gyr.splice(0, i); }
    }
  }
  const BOX = (() => {
    const X = 1.5, Y = 1.0, Z = 0.2, v = [];
    for (const x of [-X, X]) for (const y of [-Y, Y]) for (const z of [-Z, Z]) v.push([x, y, z]);
    return { v, f: [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]], n: [[-1, 0, 0], [1, 0, 0], [0, -1, 0], [0, 1, 0], [0, 0, -1], [0, 0, 1]] };
  })();
  function project(p, s, cx, cy) {
    const a = -0.6, e = 0.45, x1 = p[0] * Math.cos(a) - p[1] * Math.sin(a), y1 = p[0] * Math.sin(a) + p[1] * Math.cos(a);
    return [cx + x1 * s, cy - (p[2] * Math.cos(e) - y1 * Math.sin(e)) * s, y1 * Math.cos(e) + p[2] * Math.sin(e)];
  }
  function drawCube(c, q) {
    const g = c.getContext("2d"), w = c.width, h = c.height;
    g.clearRect(0, 0, w, h);
    if (!q) return;
    const s = Math.min(w, h) * 0.24, cx = w / 2, cy = h / 2, k = w / (c.clientWidth || w);
    const P = BOX.v.map((v) => project(rot(q, v), s, cx, cy));
    const faces = BOX.f.map((f, i) => ({ f, z: f.reduce((a, j) => a + P[j][2], 0) / 4, n: rot(q, BOX.n[i]), top: i === 5 }));
    faces.sort((a, b) => a.z - b.z);
    for (const F of faces) {
      const light = Math.max(0.25, 0.55 + 0.45 * (F.n[2] * 0.8 + F.n[0] * 0.2));
      g.beginPath(); F.f.forEach((j, i) => (i ? g.lineTo(P[j][0], P[j][1]) : g.moveTo(P[j][0], P[j][1]))); g.closePath();
      g.globalAlpha = 0.25 + 0.6 * light; g.fillStyle = F.top ? css("--accent") : css("--text-3"); g.fill();
      g.globalAlpha = 1; g.strokeStyle = css("--border-strong"); g.lineWidth = 1; g.stroke();
    }
    const o = project([0, 0, 0], s, cx, cy);
    [["--roll", [2.2, 0, 0]], ["--pitch", [0, 1.7, 0]], ["--yaw", [0, 0, 1.3]]].forEach(([col, v]) => {
      const p = project(rot(q, v), s, cx, cy);
      g.strokeStyle = css(col); g.lineWidth = 2 * k; g.beginPath(); g.moveTo(o[0], o[1]); g.lineTo(p[0], p[1]); g.stroke();
    });
  }
  function drawPlot(c, L) {
    const g = c.getContext("2d"), w = c.width, h = c.height, k = w / (c.clientWidth || w);
    g.clearRect(0, 0, w, h);
    g.strokeStyle = css("--border"); g.lineWidth = 1; g.beginPath(); g.moveTo(0, h / 2); g.lineTo(w, h / 2); g.stroke();
    const src = PLOT === "acc" ? L.acc : PLOT === "gyr" ? L.gyr : L.a;
    g.fillStyle = css("--text-3"); g.font = `${10 * k}px ui-monospace, Consolas, monospace`;
    if (L.t.length < 2 || (PLOT !== "ang" && !src.some(Boolean))) {
      if (PLOT !== "ang") { g.textAlign = "center"; g.fillText("accelerometer / gyroscope (50 Hz) stream only while recording", w / 2, h / 2 - 6 * k); }
      return;
    }
    const t1 = L.t[L.t.length - 1], t0 = t1 - WIN;
    let i0 = 0; while (i0 < L.t.length && L.t[i0] < t0) i0++;
    let m = PLOT === "acc" ? 12 : 30;
    for (let i = i0; i < src.length; i++) if (src[i]) for (const v of src[i]) m = Math.max(m, Math.abs(v));
    m = PLOT === "ang" ? Math.min(180, Math.ceil(m / 30) * 30) : Math.ceil(m);
    // More samples than pixels (30 s = 3000 samples): draw each pixel column's lowest and highest value. The columns are
    // fixed in time (not counted from the left edge), so a peak that is drawn once keeps its height while it scrolls;
    // taking every n-th sample from the left edge picked other samples at every redraw and the past trace kept changing.
    const col = WIN / w;                                      // seconds per pixel column
    ["--roll", "--pitch", "--yaw"].forEach((cname, j) => {
      g.strokeStyle = css(cname); g.lineWidth = 1.5 * k; g.beginPath();
      const Y = (v) => h / 2 - v / m * (h / 2 - 2);
      let prev = null, pen = false, b = null, lo = 0, hi = 0, loFirst = true, last = 0;
      const flush = () => {
        if (b == null) return;
        const x = ((b + 0.5) * col - t0) / WIN * w;
        const a = loFirst ? lo : hi, z = loFirst ? hi : lo;
        if (pen) g.lineTo(x, Y(a)); else g.moveTo(x, Y(a));
        if (z !== a) g.lineTo(x, Y(z));
        if (last !== z) g.lineTo(x, Y(last));
        pen = true; b = null;
      };
      for (let i = i0; i < L.t.length; i++) {
        const v = src[i] && src[i][j];
        if (v == null) { flush(); pen = false; prev = null; continue; }
        if (PLOT === "ang" && prev != null && Math.abs(v - prev) > 180) { flush(); pen = false; }   // ±180° wrap: no line across
        const bi = Math.floor(L.t[i] / col);
        if (bi !== b) { flush(); b = bi; lo = hi = v; loFirst = true; }
        else if (v < lo) { lo = v; loFirst = false; }
        else if (v > hi) { hi = v; loFirst = true; }
        last = v; prev = v;
      }
      flush();
      g.stroke();
    });
    g.textAlign = "left";
    g.fillText(`±${m}${PLOT === "acc" ? " m/s²" : PLOT === "gyr" ? " °/s" : "°"} · ${WIN} s`, 4 * k, 12 * k);
  }
  // ---------------- EMG live view (Trigno SDK stream: 5 ms bins of min / max / sum of squares per sensor) ----------------
  const EMG = { key: "", slots: [], labels: [], binS: 0.005, bins: [], rows: [] };
  let EMGVIEW = LS.get("emgView", "raw"), EMGSCALE = +LS.get("emgScale", 0);
  for (const [seg, attr, get, set] of [["emgViewSeg", "v", () => EMGVIEW, (v) => { EMGVIEW = v; LS.set("emgView", v); }],
                                        ["emgScaleSeg", "s", () => String(EMGSCALE), (v) => { EMGSCALE = +v; LS.set("emgScale", +v); }]]) {
    for (const b of $(seg).querySelectorAll("button")) {
      b.classList.toggle("on", b.dataset[attr] === get());
      b.onclick = () => { set(b.dataset[attr]); for (const x of $(seg).querySelectorAll("button")) x.classList.toggle("on", x === b); };
    }
  }
  $("btnEmgLive").onclick = async () => {
    const on = !(S && S.emg && S.emg.monitor);
    $("btnEmgLive").disabled = true;
    if (on) toast("Starting the Trigno stream (takes ~3 s)…");
    await tryApi("/api/emg/live", { on });
  };
  function emgSetup(meta) {                        // rebuild the rows when the streamed sensors change
    const key = JSON.stringify([meta.slots, meta.labels]);
    if (key === EMG.key) return;
    EMG.key = key; EMG.slots = meta.slots; EMG.labels = meta.labels; EMG.binS = meta.bin_s || 0.005; EMG.bins = [];
    const box = $("emgTraces");
    box.innerHTML = meta.slots.map((s, i) => `<div class="emgrow"><div class="emglab"><b>${esc(meta.labels[i])}</b><span class="mono" data-v></span></div><canvas class="emgplot"></canvas></div>`).join("");
    document.documentElement.style.setProperty("--emg-n", String(Math.max(1, meta.slots.length)));   // mvc.css: rows fill one screen
    EMG.rows = [...box.querySelectorAll(".emgrow")].map((el) => ({ el, c: el.querySelector("canvas"), v: el.querySelector("[data-v]") }));
    sizeEmg();
  }
  function sizeEmg() {
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    for (const r of EMG.rows) {
      const w = r.c.clientWidth, h = r.c.clientHeight;
      if (w && h && (r.c.width !== Math.round(w * dpr) || r.c.height !== Math.round(h * dpr))) { r.c.width = Math.round(w * dpr); r.c.height = Math.round(h * dpr); }
    }
  }
  window.addEventListener("resize", sizeEmg);
  // Task recording, three columns: the IMU and EMG plots stretch with their panels (app.css), so the canvases follow
  // every change of the panels' size (EMG rows appear, a fold closes), not only window resizes.
  if (window.ResizeObserver) {
    const ro = new ResizeObserver(() => { sizeCanvases(); sizeEmg(); });
    ro.observe($("pods")); ro.observe($("emgTraces"));
  }
  function onEmg(bins) {
    if (!EMG.slots.length) return;
    const last = EMG.bins.length ? EMG.bins[EMG.bins.length - 1][0] : -1;
    for (const b of bins) {
      if (b[0] <= last && b[0] > last - 10) continue;        // already have it
      if (b[0] < last) EMG.bins = [];                         // a new stream started: seq began again
      EMG.bins.push(b);
    }
    if (EMG.bins.length > 6400) EMG.bins.splice(0, EMG.bins.length - 6400);
  }
  function renderEmgView() {
    const m = S && S.emg, meta = m && m.live_meta;
    if (!m) return;
    const conn = m.connected, run = meta && meta.running;
    $("foldEmg").hidden = !m.cfg.enabled && !run;      // EMG off in Settings: no EMG section
    if (run && meta.slots.length) emgSetup(meta);
    const btn = $("btnEmgLive");
    btn.disabled = !conn || m.busy || st2busy();
    btn.classList.toggle("on", !!m.monitor);
    btn.lastChild.textContent = m.monitor ? "Live view on" : "Live view";
    const ns = run ? meta.slots.length : 0;
    const sum = !conn ? "not connected" : run && !ns ? "no active sensor"
      : run ? `${ns} sensor${ns === 1 ? "" : "s"} · ${m.streaming ? "recording" : "live"}` : "not streaming";
    setTxt("sumEmg", sum);
    if (!run || !ns) {
      const msg = !conn ? "Connect the Trigno base: Settings → Delsys EMG → Connect."
        : run ? "No active sensor: switch the sensors on (Trigno Control Utility), then press Live view again."
        : "Press Live view to watch the EMG, or start a trial with Record EMG on.";
      if ($("emgTraces").dataset.msg !== msg || EMG.rows.length) {
        $("emgTraces").innerHTML = `<div class="empty">${esc(msg)}</div>`; $("emgTraces").dataset.msg = msg;
        EMG.rows = []; EMG.key = "";
      }
    } else $("emgTraces").dataset.msg = "";
  }
  function st2busy() { return S && (S.state === "starting" || S.state === "stopping"); }
  // cue phases of the MVC / RVC page (mvc.js): window.EMGMARKS = [{seq, phase}] at the live-view bin seen when the
  // phase changed; "ready" and "go" spans are shaded until the next mark
  window.emgSeq = () => (EMG.bins.length ? EMG.bins[EMG.bins.length - 1][0] : null);
  function emgMarks(g, s0, s1, n, w, h) {
    const M = window.EMGMARKS; if (!M || !M.length) return;
    for (let i = 0; i < M.length; i++) {
      const m = M[i], fill = { ready: "--warn-soft", go: "--bad-soft" }[m.phase];
      if (!fill || m.seq > s1 + 50) continue;                  // a mark from an earlier stream
      const e = i + 1 < M.length ? M[i + 1].seq : s1;
      if (e < s0) continue;
      const x0 = Math.max(0, (m.seq - s0) / n * w), x1 = Math.min(w, (e - s0) / n * w);
      g.fillStyle = css(fill); g.fillRect(x0, 0, Math.max(1, x1 - x0), h);
      if (m.phase === "go") { g.fillStyle = css("--bad"); g.fillRect(x0, 0, 1.5, h); }
    }
  }
  function drawEmg() {
    const B = EMG.bins; if (!B.length) { for (const r of EMG.rows) r.c.getContext("2d").clearRect(0, 0, r.c.width, r.c.height); return; }
    const n = Math.round(WIN / EMG.binS), s1 = B[B.length - 1][0], s0 = s1 - n;
    let i0 = B.length - 1; while (i0 > 0 && B[i0 - 1][0] > s0) i0--;
    const per = 10;                                    // RMS: 10 bins = 50 ms at 2000 Hz
    EMG.rows.forEach((r, j) => {
      const c = r.c, g = c.getContext("2d"), w = c.width, h = c.height, k = w / (c.clientWidth || w);
      g.clearRect(0, 0, w, h);
      emgMarks(g, s0, s1, n, w, h);
      g.strokeStyle = css("--border"); g.lineWidth = 1; g.beginPath();
      const y0 = EMGVIEW === "rms" ? h - 2 : h / 2; g.moveTo(0, y0); g.lineTo(w, y0); g.stroke();
      // per pixel column: min / max (raw) or the RMS of the bins in it (moving 50 ms)
      const cols = new Map();
      let peak = 0, sq = 0, cnt = 0;
      const rmsq = [];
      for (let i = i0; i < B.length; i++) {
        const d = B[i][1][j]; if (!d || !isFinite(d[0])) continue;
        const x = Math.floor((B[i][0] - s0) / n * w);
        const mn = d[0] * 1000, mx = d[1] * 1000;              // V -> mV
        rmsq.push(d[2]); if (rmsq.length > per) rmsq.shift();
        const rms = Math.sqrt(rmsq.reduce((a, b) => a + b, 0) / (rmsq.length * 10)) * 1000;
        const o = cols.get(x) || [Infinity, -Infinity, 0];
        o[0] = Math.min(o[0], mn); o[1] = Math.max(o[1], mx); o[2] = Math.max(o[2], rms); cols.set(x, o);
        peak = Math.max(peak, Math.abs(mn), Math.abs(mx)); sq += d[2]; cnt += 10;
      }
      const rmsAll = cnt ? Math.sqrt(sq / cnt) * 1000 : 0;
      let lim = EMGSCALE || (EMGVIEW === "rms" ? Math.max(...[...cols.values()].map((o) => o[2]), 0.01) : Math.max(peak, 0.01));
      if (!EMGSCALE) { const nice = [0.02, 0.05, 0.1, 0.2, 0.5, 1, 2, 5, 10]; lim = nice.find((x) => x >= lim) || lim; }
      g.strokeStyle = css(EMGVIEW === "rms" ? "--accent" : "--roll"); g.lineWidth = Math.max(1, 1 * k); g.beginPath();
      if (EMGVIEW === "rms") {
        let first = true;
        for (const [x, o] of [...cols.entries()].sort((a, b) => a[0] - b[0])) {
          const y = h - 2 - Math.min(1, o[2] / lim) * (h - 4);
          if (first) { g.moveTo(x, y); first = false; } else g.lineTo(x, y);
        }
      } else {
        for (const [x, o] of cols) {
          const ya = h / 2 - Math.max(-1, Math.min(1, o[1] / lim)) * (h / 2 - 2), yb = h / 2 - Math.max(-1, Math.min(1, o[0] / lim)) * (h / 2 - 2);
          g.moveTo(x + 0.5, ya); g.lineTo(x + 0.5, Math.max(yb, ya + 1));
        }
      }
      g.stroke();
      g.fillStyle = css("--text-3"); g.font = `${10 * k}px ui-monospace, Consolas, monospace`; g.textAlign = "left";
      g.fillText(`${EMGVIEW === "rms" ? "0–" : "±"}${lim} mV · ${WIN} s`, 4 * k, 12 * k);
      const t = `RMS ${rmsAll < 1 ? (rmsAll * 1000).toFixed(0) + " µV" : rmsAll.toFixed(2) + " mV"}`;
      if (r.v.textContent !== t) r.v.textContent = t;
    });
  }

  let frameNo = 0;
  function render() {
    frameNo++;
    const shown = $("foldImu").classList.contains("open") && $("foldImu").closest(".view.on");
    if (shown && frameNo % 2 === 0) {
      for (const n of names) {
        const L = live[n]; if (!L) continue;
        drawCube(L.cube, L.q ? disp(n, L.q) : null);
        drawPlot(L.plot, L);
        const a = L.a[L.a.length - 1], m = L.el.querySelectorAll(".metric b");
        if (a) {
          m[0].textContent = a[0].toFixed(1) + "°"; m[1].textContent = a[1].toFixed(1) + "°"; m[2].textContent = a[2].toFixed(1) + "°";
          // pitch near ±90° (board standing upright): roll and yaw are not defined there and jump; grey them out
          const g = Math.abs(a[1]) > 80;
          for (const k of [0, 2]) {
            const mt = m[k].parentElement;
            if (mt.classList.contains("gimbal") !== g) {
              mt.classList.toggle("gimbal", g);
              mt.title = g ? "Pitch is near ±90° (board upright): roll and yaw are not defined there and can jump. The quaternion and the 3D view are fine." : "";
            }
          }
        }
      }
    }
    const emgShown = $("foldEmg").classList.contains("open") && $("foldEmg").closest(".view.on");
    if (emgShown && frameNo % 2 === 1 && EMG.rows.length) { sizeEmg(); drawEmg(); }
    requestAnimationFrame(render);
  }
  requestAnimationFrame(render);

  // ---------------- event log ----------------
  for (const b of $("logSeg").querySelectorAll("button")) b.onclick = () => {
    for (const x of $("logSeg").querySelectorAll("button")) x.classList.toggle("on", x === b);
    $("log").classList.toggle("onlywarn", b.dataset.l === "warn");
  };
  let warnN = 0;
  function addLog(items) {
    const el = $("log"), atEnd = el.scrollTop + el.clientHeight >= el.scrollHeight - 8;
    for (const it of items) {
      if (it.text.startsWith("@stat") || it.text.startsWith("# columns") || it.text.startsWith("@pong")) continue;
      const d = document.createElement("div");                // IMU DAQ log row: time · source · message
      d.className = "e" + (it.level === "error" ? " error" : it.level === "warn" ? " warn" : "");
      d.innerHTML = `<span class="t">${new Date(it.t * 1000).toLocaleTimeString()}</span><span class="s"></span><span class="m"></span>`;
      d.querySelector(".s").textContent = it.src || "";
      d.querySelector(".m").textContent = it.text;
      el.appendChild(d);
      if (it.level === "warn" || it.level === "error") warnN++;
    }
    while (el.children.length > 600) el.firstChild.remove();
    if (atEnd) el.scrollTop = el.scrollHeight;
    $("sumLog").textContent = warnN ? `${warnN} warning(s)` : "";
  }

  // ---------------- saved recordings (right panel) ----------------
  let FILES = [], openRel = LS.get("openRel", null);
  async function loadFiles() {
    const j = await api("/api/sessions").catch(() => null);
    if (!j) return;
    FILES = j.sessions || [];
    renderFiles();
    markTasksDone();
  }
  // Step 4 is finished once every task of tasks.json has its trials saved for the date and participant on screen.
  // A trial counts once (by its number); calibration, MVC / RVC and other participants' recordings do not count.
  function markTasksDone() {
    const w = who(), day = dateId(w.date), sub = cleanId(w.subject), seen = {};
    for (const s of FILES) {
      const d = String(s.date || "").replace(/-/g, "");
      if ((d.length === 8 ? d.slice(2) : d) !== day || s.subject !== sub || !TASKS.some((t) => t.key === s.task)) continue;
      (seen[s.task] = seen[s.task] || new Set()).add(String(s.trial_n));
    }
    TRIALS_DONE = Object.fromEntries(Object.entries(seen).map(([k, v]) => [k, v.size]));
    markFlow("record", TASKS.length > 0 && TASKS.every((t) => (TRIALS_DONE[t.key] || 0) >= trialsNeeded(t)));
    renderTaskGrid();
  }
  $("btnRefreshFiles").onclick = loadFiles;
  $("btnOpenData").onclick = () => tryApi("/api/open", {});
  $("filesSearch").addEventListener("input", renderFiles);
  const fmtB = (b) => (b > 1e6 ? (b / 1e6).toFixed(1) + " MB" : (b / 1e3).toFixed(0) + " kB");
  const DESC = { "imu.csv": "frames received over the link", "imu_filled.csv": "imu.csv with gaps filled from the SD copy",
    "events.csv": "start, stop, markers, link drops", "summary.json": "frames, missing frames, SD file", "session.json": "what, who, when",
    "spine_cal.json": "static calibration at the time", "jig_alignment.json": "jig alignment of the subject", "jig_calibration.json": "six-face result",
    "jig_calibration.csv": "six-face result (table)", "session_info.json": "session information", "participant.json": "participant information",
    "video/video.json": "GoPro: start / stop times, settings, copied files" };
  function renderFiles() {
    const q = $("filesSearch").value.trim().toLowerCase();
    const list = FILES.filter((s) => !q || `${s.rel} ${s.subject} ${s.task} ${s.notes}`.toLowerCase().includes(q));
    $("filesCount").textContent = FILES.length ? String(list.length) : "";
    const dump = S && S.dump, box = $("sessions");
    box.innerHTML = list.length ? "" : `<div class="empty">${FILES.length ? "No match." : "No recordings yet."}</div>`;
    let grp = "";
    for (const s of list.slice(0, 120)) {
      const g = `${s.date} · ${s.subject}`;
      if (g !== grp) { grp = g; const h = document.createElement("div"); h.className = "sessgroup"; h.textContent = g; box.appendChild(h); }
      const el = document.createElement("div");
      el.className = "sess2" + (s.rel === openRel ? " open" : "");
      const tk = TASKS.find((x) => x.key === s.task);
      const title = s.task === "jigcal" ? "Six-face jig calibration" : tk ? tk.name : s.task;
      const tag = s.no_imu ? `<span class="pill tag" title="Recorded with IMU recording off: EMG / video only">no IMU</span>` : s.missing ? (s.filled ? `<span class="pill ok tag">SD filled</span>` : `<span class="pill warn tag">${s.missing} missing</span>`) : `<span class="pill ok tag">complete</span>`;
      const fetching = dump && dump.rel === s.rel;
      const hasFilled = s.files.some((x) => x.name === "imu_filled.csv");
      el.innerHTML = `<div class="sh"><span class="who">${esc(title)} · trial ${String(s.trial_n).padStart(2, "0")}</span>${tag}` +
        `<span class="meta">${esc((s.started || "").slice(11, 16))} · ${s.duration_s ?? 0} s · ${s.no_imu ? (s.samples ? `${s.samples.toLocaleString()} EMG samples` : "video") : `${(s.frames ?? 0).toLocaleString()} frames`} · ${fmtB(s.bytes)}</span></div>` +
        `<div class="fl">${s.files.map((f) => `<div class="f${f.name === (hasFilled ? "imu_filled.csv" : "imu.csv") ? " main" : ""}">` +
          `<span class="nm">${esc(f.name)}</span><span class="sz">${fmtB(f.bytes)}</span><span class="ds">${esc(DESC[f.name] || (f.name.startsWith("sd_") ? "the Teensy's SD copy" : f.name.startsWith("video/") ? "GoPro video" : ""))}</span></div>`).join("")}` +
        `<div class="acts">${fetching ? `<span class="hint">fetching SD ${Math.round(100 * dump.got / (dump.size || 1))} %</span>` :
          s.sd_file && !s.files.some((f) => f.name.startsWith("sd_")) ? `<button class="btn small" data-fetch="1">Fetch SD copy</button>` : ""}` +
        `<button class="btn small ghost" data-open="1">Open folder</button><a class="btn small ghost" href="/review">Review</a></div></div>`;
      el.querySelector(".sh").onclick = () => { openRel = el.classList.toggle("open") ? s.rel : null; LS.set("openRel", openRel); };
      const fb = el.querySelector("[data-fetch]"); if (fb) fb.onclick = () => tryApi("/api/fetch_sd", { rel: s.rel }).then(() => setTimeout(loadFiles, 300));
      el.querySelector("[data-open]").onclick = () => tryApi("/api/open", { rel: s.rel });
      box.appendChild(el);
    }
    $("filesFoot").textContent = S ? `data folder: ${S.data_dir}` : "";
  }

  // ---------------- 3a · jig alignment (per participant) ----------------
  let jigCap = null, jigSecs = LS.get("jigSecs", 5);
  for (const b of $("jigSecs").querySelectorAll("button")) {
    b.classList.toggle("on", +b.dataset.s === jigSecs);
    b.onclick = () => { jigSecs = +b.dataset.s; LS.set("jigSecs", jigSecs); for (const x of $("jigSecs").querySelectorAll("button")) x.classList.toggle("on", x === b); };
  }
  function jigRefOptions() {
    const sel = $("jigRef"), key = names.join(",");
    if (sel.dataset.key === key) return;
    const want = sel.value || LS.get("jigRef", "");
    sel.dataset.key = key;
    sel.innerHTML = names.map((n) => `<option>${esc(n)}</option>`).join("");
    if (names.includes(want)) sel.value = want;
  }
  $("jigRef").onchange = () => LS.set("jigRef", $("jigRef").value);
  $("btnJigCap").onclick = () => {
    if (jigCap) return;
    const ok = names.filter((n) => S && S.pods.find((p) => p.name === n && p.ok));
    if (!ok.length) { toast("No live IMU data", true); return; }
    jigCap = { t0: performance.now(), secs: jigSecs, samples: Object.fromEntries(ok.map((n) => [n, []])) };
    $("jigProg").classList.remove("hidden"); $("btnJigCap").disabled = true;
    const tick = () => {
      if (!jigCap) return;
      const f = (performance.now() - jigCap.t0) / 1000 / jigCap.secs;
      $("jigBar").style.width = `${Math.min(100, f * 100).toFixed(0)}%`;
      $("jigLeft").textContent = `Keep the jig still… ${Math.max(0, jigCap.secs * (1 - f)).toFixed(1)} s`;
      if (f >= 1) finishJig(); else setTimeout(tick, 100);
    };
    tick();
  };
  async function finishJig() {
    const c = jigCap; jigCap = null;
    $("jigProg").classList.add("hidden"); $("btnJigCap").disabled = false;
    const ns = Object.keys(c.samples).filter((n) => c.samples[n].length >= 10);
    if (!ns.length) { toast("No IMU samples during the capture", true); return; }
    const ref = ns.includes($("jigRef").value) ? $("jigRef").value : ns[0];
    const out = { when: new Date().toISOString(), seconds: c.secs, reference: ref, quat_mode: "game",
      note: "q_mean = average quaternion (w, x, y, z) of each IMU while all sit in the jig with the same orientation. " +
        "q_world_offset = q_imu * conj(q_ref): rotation from the reference IMU's world frame to this IMU's; heading_to_ref_deg is its yaw.", imus: {} };
    const qr = qmean(c.samples[ref]);
    for (const n of ns) {
      const qs = c.samples[n], q = qmean(qs);
      const dev = Math.max(...qs.map((x) => { const d = qmul(qconj(q), x); return 2 * Math.acos(Math.min(1, Math.abs(d[0]))) * D; }));
      const off = qpos(qnorm(qmul(q, qconj(qr)))), rel = qmul(qconj(qr), q), e = rpy(q);
      out.imus[n] = { samples: qs.length, q_mean: q.map((v) => +v.toFixed(6)), roll_deg: +e[0].toFixed(2), pitch_deg: +e[1].toFixed(2), yaw_deg: +e[2].toFixed(2),
        still_max_deg: +dev.toFixed(2), gyro_rms_dps: null, angle_to_ref_deg: +(2 * Math.acos(Math.min(1, Math.abs(rel[0]))) * D).toFixed(2),
        tilt_to_ref_deg: +angDeg(upInSensor(q), upInSensor(qr)).toFixed(2), heading_to_ref_deg: +rpy(off)[2].toFixed(2), q_world_offset: off.map((v) => +v.toFixed(6)) };
    }
    out.ok = ns.every((n) => out.imus[n].still_max_deg < 1.5 && out.imus[n].tilt_to_ref_deg < 3);
    renderJig(out);
    const w = who();
    if (await tryApi("/api/info", { ...w, kind: "jig_alignment", data: out })) {
      JIG = out;                                    // the next still hold uses this alignment
      setJigOff();                                  // and the IMU cards show the boards in the aligned frame from now on
      toast(`Jig alignment saved (${ns.length} IMUs) · data/${dateId(w.date)}/${w.subject}/jig_alignment.json`, !out.ok);
      markFlow("cal-jig", true);
    }
  }
  let JIG_O = null;
  function jigPill(o) {
    JIG_O = o || null;
    const p = $("jigPill"), lost = !!o && CAL_JIGLOST.length > 0, redo = lost && (S && S.spine_cal_jig_lost || {}).stage === "in_cal";
    p.textContent = !o ? "NOT DONE" : lost ? `${redo ? "REDO · " : ""}${CAL_JIGLOST.join(", ")} RESTARTED` : o.ok ? "OK " + new Date(o.when).toTimeString().slice(0, 5) : "CHECK";
    p.className = "pill " + (!o ? "" : redo ? "bad" : lost ? "warn" : o.ok ? "ok" : "warn");
  }
  function renderJig(o) {
    jigPill(o);
    const lvl = (v, ok, warn) => (v == null ? "" : v < ok ? "good" : v < warn ? "warn" : "bad");
    const rows = Object.entries(o.imus || {}).map(([n, r]) => `<tr><td><b>${esc(n)}</b>${n === o.reference ? ' <span class="hint">ref</span>' : ""}</td>` +
      `<td class="mono">${r.q_mean.map((v) => v.toFixed(4)).join(", ")}</td>` +
      `<td class="mono">${r.roll_deg.toFixed(1)} / ${r.pitch_deg.toFixed(1)} / ${r.yaw_deg.toFixed(1)}</td>` +
      `<td class="mono ${lvl(r.tilt_to_ref_deg, 2, 5)}">${r.tilt_to_ref_deg.toFixed(2)}°</td>` +
      `<td class="mono">${r.heading_to_ref_deg.toFixed(1)}°</td>` +
      `<td class="mono ${lvl(r.still_max_deg, 0.5, 1.5)}">${r.still_max_deg.toFixed(2)}°</td></tr>`).join("");
    $("jigRes").innerHTML = `<table><thead><tr><th>IMU</th><th>q mean (w, x, y, z)</th><th>roll / pitch / yaw</th>` +
      `<th title="Angle between the two IMUs' gravity directions: should be ~0 in the jig">tilt vs ref</th>` +
      `<th title="Heading offset of this IMU's world frame (game RV: set at IMU start)">heading vs ref</th>` +
      `<th title="Largest deviation from the mean during the capture">moved</th></tr></thead><tbody>${rows}</tbody></table>` +
      `<p class="cap">${new Date(o.when).toLocaleString()} · game rotation vector · ${o.seconds} s` +
      (o.ok ? "" : ' · <span class="warn">tilt ≥ 3° or the jig moved: check the boards sit flat, capture again</span>') + "</p>";
  }

  // ---------------- 3b / 3c · still hold and forward bend (same maths as the Spine view) ----------------
  // cal = {q0: {imu: quaternion}, B: body axes quaternion, map: {segment: imu}, when, height_cm}; the server keeps it
  let CAL = null, calSecs = LS.get("calSecs", 10);
  for (const b of $("calSecs").querySelectorAll("button")) {
    b.classList.toggle("on", +b.dataset.s === calSecs);
    b.onclick = () => { calSecs = +b.dataset.s; LS.set("calSecs", calSecs); for (const x of $("calSecs").querySelectorAll("button")) x.classList.toggle("on", x === b); };
  }
  // The calibration belongs to the participant (data/<date>/<subject>/spine_cal.json): tell the server whose it is.
  // Jig alignment (3a) puts every IMU into the reference IMU's world frame: q_aligned = conj(offset) * q.
  let JIG = null, CAL_STALE = [], CAL_JIGLOST = [], calRev = null;
  window.addEventListener("hashchange", () => { if (location.hash === "#cal") loadCalSources(); });
  const alignQ = (al, n, q) => (al && al[n] ? qmul(qconj(al[n]), q) : q);
  // Offsets for the IMU cards: the participant's jig alignment; the calibration's copy of the same alignment when it
  // has one (a heading re-zero after an IMU restart updates that copy).
  function setJigOff() {
    const imus = (JIG && JIG.imus) || {}, c = CAL || {}, off = {};
    for (const [n, r] of Object.entries(imus)) if (r && r.q_world_offset && r.q_world_offset.length === 4) off[n] = r.q_world_offset;
    if (c.q0 && c.align && JIG && c.align_when === JIG.when) Object.assign(off, c.align);
    const had = !!jigOff, changed = JSON.stringify(off) !== JSON.stringify(jigOff || {});
    jigOff = Object.keys(off).length ? off : null; jigOffRef = (JIG && JIG.reference) || "";
    if (changed || had !== !!jigOff) for (const n of names) if (live[n]) { live[n].t.length = 0; live[n].a.length = 0; live[n].acc.length = 0; live[n].gyr.length = 0; }   // angle traces: one frame only
  }
  async function loadSpineCal() {
    const w = who();
    const j = await api("/api/spine_cal/select", { date: w.date, subject: w.subject }).catch(() => null);
    if (!j) return;
    CAL = j.cal || {}; CAL_STALE = j.stale || [];
    renderCal(); loadCalSources();
  }
  async function readSpineCal() {                   // the active calibration, without changing whose it is
    const j = await api("/api/spine_cal").catch(() => null);
    if (!j) return;
    CAL = j.cal || {}; CAL_STALE = j.stale || [];
    renderCal();
  }
  async function saveSpineCal(patch) {
    const base = (await api("/api/spine_cal").catch(() => ({ cal: {} }))).cal || {};
    const j = await tryApi("/api/spine_cal", { ...base, ...patch });
    if (j) {
      CAL = j.cal; renderCal();
      if (fr.contentWindow && fr.dataset.on === "1") fr.contentWindow.postMessage({ type: "spinecal", cal: CAL }, location.origin);
    }
  }
  function calMap() {                              // segment -> IMU: the saved one, else IMUs named after their segment
    const out = {};
    for (const n of names) out[n] = n;
    for (const [seg, imu] of Object.entries((CAL && CAL.map) || {})) if (imu && names.includes(imu)) out[seg] = imu;
    return out;
  }
  function renderCal() {
    setJigOff();
    // A restart after the still hold is repaired by a 3 s still stand (bar at the top): nothing here has to be redone,
    // so the pills stay OK. Only an IMU that restarted before the still hold loses the jig alignment (REDO).
    const c = CAL || {}, stale = CAL_JIGLOST.length > 0 && !!(c.q0 && (S && S.spine_cal_jig_lost || {}).stage === "in_cal");
    const still = !!(c.q0 && Object.keys(c.q0).length) && !stale, bend = still && !!c.B;
    const src = c.source || {}, short = (rel) => (rel || "").split("/").pop().replace(/^.*?_(\w+_trial\d+)$/, "$1");
    $("calPill").textContent = stale ? "REDO" : still ? "OK " + (src.still ? short(src.still) : c.when ? new Date(c.when).toTimeString().slice(0, 5) : "") : "NOT DONE";
    $("calPill").className = "pill " + (stale ? "bad" : still ? "ok" : "");
    $("bendPill").textContent = stale ? "REDO" : bend ? "OK" + (src.bend ? " " + short(src.bend) : "") : still ? "TO DO" : "NOT DONE";
    $("bendPill").className = "pill " + (stale ? "bad" : bend ? "ok" : still ? "warn" : "");
    $("btnBendRec").disabled = !still || !$("calSrcBend").value;
    renderCalRec();
    jigPill(JIG_O);
    const rz = Object.entries(c.align_when_imu || {}).map(([n, t]) => `${n} ${new Date(t).toLocaleTimeString()}`).join(", ");
    $("calAlign").textContent = !c.q0 ? "" : c.align ? `Headings aligned with the jig alignment of ${c.align_when ? new Date(c.align_when).toLocaleTimeString() : "?"}` +
      (rz ? `; set again after a restart: ${rz}.` : ".") + ((c.heading_standing || []).length ? ` From the standing posture (jig alignment lost): ${c.heading_standing.join(", ")}.` : "")
      : "No jig alignment was used: the IMUs' headings are not aligned (do 3a first, then the still hold).";
    $("calAlign").className = "cap " + (c.q0 && !c.align ? "warn" : "");
    markFlow("cal-still", still); markFlow("cal-bend", bend);
    const h = $("spineHint");
    h.textContent = stale ? "jig alignment lost: IMU restarted" : CAL_STALE.length ? "IMU restarted: 3 s still stand"
      : bend ? "calibrated" : still ? "forward bend missing" : "not calibrated";
    h.className = "hint " + (bend && !CAL_STALE.length ? "" : "warn");
  }
  // 3b / 3c from saved recordings (the default): the participant's Static and flexion trials
  async function loadCalSources() {
    const j = await api("/api/spine_cal/sources").catch(() => null);
    if (!j) return;
    for (const [kind, id] of [["still", "calSrcStill"], ["bend", "calSrcBend"]]) {
      const sel = $(id), keep = sel.value;
      sel.innerHTML = j[kind].length ? j[kind].map((r) => `<option value="${esc(r.rel)}">${esc(r.name)} · ${esc(r.when)}</option>`).join("")
        : `<option value="">${kind === "still" ? "no still-hold recording yet" : "no forward-bend recording yet"}</option>`;
      if ([...sel.options].some((o) => o.value === keep)) sel.value = keep;
    }
    $("btnCalRec").disabled = !$("calSrcStill").value;
    renderCal();
  }
  async function calFromRec(kind) {
    const rel = $(kind === "still" ? "calSrcStill" : "calSrcBend").value;
    if (!rel) return;
    const out = $(kind === "still" ? "calRes" : "bendRes");
    out.innerHTML = '<span class="hint">Computing…</span>';
    const j = await api("/api/spine_cal/from_recording", { kind, rel }).catch((e) => ({ failed: e.message }));
    if (j.failed) {                                  // saved, but not usable: keep the reason on the card
      toast(j.failed, true);
      out.innerHTML = `<span class="warn">${esc(rel.split("/").pop())} was saved but not used: ${esc(j.failed)}</span>`;
      return;
    }
    CAL = j.cal; CAL_STALE = j.stale || []; renderCal();
    if (fr.contentWindow && fr.dataset.on === "1") fr.contentWindow.postMessage({ type: "spinecal", cal: CAL }, location.origin);
    const r = j.result;
    out.innerHTML = kind === "still"
      ? `<span class="good">Neutral from ${esc(rel.split("/").pop())} (${Object.keys(r.q0).length} IMUs, stillest 3 s at ${r.window_s[0]}–${r.window_s[1]} s, moved ${r.moved_deg}°).</span>` +
        (Object.keys(r.rezeroed || {}).length ? ` <span class="good">Heading restored from this still hold: ${Object.entries(r.rezeroed).map(([n, v]) => `${esc(n)} ${v >= 0 ? "+" : "−"}${Math.abs(v).toFixed(1)}°`).join(", ")}.</span>` : "") +
        (Object.keys(r.standing || {}).length ? ` <span class="warn">Jig alignment lost for ${esc(Object.keys(r.standing).join(", "))} (restarted before this still hold): heading taken from the standing posture, yaw offset ${Object.entries(r.standing).map(([n, v]) => `${esc(n)} ${v >= 0 ? "+" : "−"}${Math.abs(v).toFixed(1)}°`).join(", ")}. A housing twisted on the back counts 1:1.</span>` : "") +
        ((r.jig_lost || []).length ? ` <span class="warn">${esc(r.jig_lost.join(", "))} restarted before this still hold and its x axis is not horizontal: no heading. Redo the jig alignment (a), then this still hold.</span>` : "")
      : `<span class="${r.twist_deg > 25 ? "warn" : "good"}">Body axes from ${esc(rel.split("/").pop())} · peak bend ${r.peak_deg.toFixed(0)}°` +
        (r.twist_deg > 25 ? ` · ${r.twist_deg.toFixed(0)}° of twist in the bend: use a straighter trial if angles look mixed` : "") + "</span>";
    if (kind === "still") $("bendRes").innerHTML = "";
  }
  // 3b / 3c are recorded right here and saved like any trial (tasks "calstill" / "calbend", 2026-12-04: no separate
  // Static task any more). The still hold stops by itself after the chosen time; the bend stops on the second press.
  // Each new recording is used as soon as it stops; earlier ones (also old Static / flexion trials) can be picked.
  const CALREC = { still: { btn: "btnCal", task: "calstill", name: "Calibration · still hold", sel: "calSrcStill", label: "Record still hold", key: "C" },
    bend: { btn: "btnBend", task: "calbend", name: "Calibration · forward bend", sel: "calSrcBend", label: "Record forward bend", key: "B" } };
  const calRecKind = () => S && S.rec ? Object.keys(CALREC).find((k) => S.rec.name.includes(`_${CALREC[k].task}_trial`)) : null;
  let calStopping = false;
  async function calRecord(kind) {
    const c = CALREC[kind];
    if (calRecKind() === kind) {                              // stop, then use the new recording
      if (calStopping) return;
      calStopping = true;
      const j = await tryApi("/api/stop", {});
      calStopping = false;
      const rel = j && j.summary && j.summary.rel;
      if (!rel) return;
      toast(`Saved ${j.summary.name || rel.split("/").pop()}: ${j.summary.frames} frames`);
      loadFiles();
      await loadCalSources();
      const sel = $(c.sel);
      if (![...sel.options].some((o) => o.value === rel)) sel.insertAdjacentHTML("afterbegin", `<option value="${esc(rel)}">${esc(rel.split("/").pop())}</option>`);
      sel.value = rel; await calFromRec(kind);
      return;
    }
    if (imuOff()) { toast("IMU recording is off (Settings · IMU recording): the IMU calibration is skipped", true); return; }
    if (kind === "bend" && CAL && CAL.q0 && CAL_STALE.length) { toast(`${CAL_STALE.join(", ")} restarted: do the 3 s still stand first (Start in the bar at the top)`, true); return; }
    if (kind === "bend" && !(CAL && CAL.q0)) { toast("Do the still hold first", true); return; }
    if (S && S.rec) { toast(`Stop the running recording (${S.rec.name}) first`, true); return; }
    if (!(S && S.link && S.link.connected) || S.state !== "idle") { toast("No board connected (step 1)", true); return; }
    const w = who();
    const tr = await api(`/api/next_trial?date=${encodeURIComponent(w.date)}&subject=${encodeURIComponent(w.subject)}&task=${c.task}`).catch(() => ({ trial: 1 }));
    const j = await tryApi("/api/start", { ...w, task: c.task, task_name: c.name, trial: tr.trial, video: false });
    if (j) toast(kind === "still" ? `Recording ${j.name}: stand still for ${calSecs} s`
      : `Recording ${j.name}: bend forward slowly and come back up, then Stop (B)`);
  }
  // ---------------- heading check: one path after an IMU restart ----------------
  // Server: _auto_rezero_loop. The bar at the top (#headingBar, every page, drawn over the page so nothing moves) says
  // which IMU restarted and what to do: stand still, upright. It fills while everyone is still and the heading is
  // restored after 3 s, with a tone. One button for the cases the automatic check leaves alone (posture outside the
  // gate, a trial recording, the automatic check switched off). The details table stays in Calibration (showRezero).
  let rezeroSeen = null;
  function renderAutoRezero(rz) {
    const last = rz.last;
    if (last && last.when !== rezeroSeen) { rezeroSeen = last.when; showRezero(last); }
  }
  const rzList = (r) => Object.entries(r.imus).filter(([, v]) => v.role === "re-zeroed")
    .map(([n, v]) => `${n} ${v.heading_deg >= 0 ? "+" : "−"}${Math.abs(v.heading_deg).toFixed(1)}°`).join(", ");
  const HB = HeadingBar.create();                   // what the x closed (headingbar.js): one click closes the bar
  let hbCond = null;                                // what the bar shows now: {group, imus, waiting} or null
  const HB_DONE_S = 8;                              // how long "Heading restored" stays
  const nf = (v, d) => (typeof v === "number" ? v.toFixed(d) : "?");
  function renderHeading() {
    const el = $("headingBar"), st = CAL_STALE, rz = S.rezero || {}, jl = S.spine_cal_jig_lost || { imus: [] };
    const now = (S.conn && S.conn.now) || Date.now() / 1000, last = rz.last, why = rz.why || "";
    const KEEP = "Jig alignment, still hold and forward bend are kept.";
    let cls = "", title = "", text = "", keep = "", prog = null, btn = "";
    if (imuOff() || !(CAL && CAL.q0) && !jl.imus.length) cls = "";
    else if (st.length) {
      cls = "warn"; title = `${st.join(", ")} restarted`; keep = KEEP;
      if (rz.state === "waiting") {
        prog = [Math.min(rz.still_s || 0, rz.need_s || 3), rz.need_s || 3];
        text = why === "hold" ? "Standing still: hold it."
          : why === "moving" ? `Participant stands still, upright, for ${prog[1]} s. Now moving ${nf(rz.moved_deg, 1) + "°"}.`
          : why === "posture" ? `${rz.posture_imu} is ${nf(rz.posture_deg, 0)}° away from the still-hold posture (limit 15°): stand upright.`
          : why === "spread" ? `The other IMUs disagree by ${nf(rz.spread_deg, 1)}° in heading (limit 3°): stand without twisting.`
          : why === "starting" ? "The IMU is starting…" : "No live data from the board.";
        if (why === "posture" || why === "spread") btn = "Use this posture";
      } else if (rz.state === "ready") {
        text = (rz.expired ? "Not still for 3 s. " : "") + (rz.recording
          ? "This trial keeps recording. After Stop (or now, if the participant stands still): press Start, stand still 3 s. This trial is corrected from the restart on."
          : "Participant stands still, upright. Then press Start: 3 s still stand.");
        btn = "Start 3 s stand";
      } else if (rz.state === "paused") {
        text = "Waiting for the board.";
      } else if (rz.state === "unavailable") {
        cls = "bad"; keep = "";
        text = "This calibration has no jig alignment, so the heading cannot be restored: do the jig alignment, still hold and forward bend.";
      } else text = rz.state === "error" ? String(rz.msg || "") : "Participant stands still, upright, for 3 s.";
    } else if (jl.imus.length) {
      cls = jl.stage === "in_cal" ? "bad" : "warn";
      title = `${jl.imus.join(", ")} restarted ${jl.stage === "in_cal" ? "before the still hold" : "after the jig alignment"}`;
      text = jl.stage === "in_cal" ? "Its heading could not be taken from the standing posture (x axis not horizontal). Redo a · jig alignment, then b · still hold and c · forward bend."
        : "Its jig alignment is lost. Record the still hold (3 b): it takes this heading from the standing posture, yaw set equal to the other IMUs. Less exact than the jig; to keep the jig's accuracy, capture the jig alignment again first.";
    } else if (last && now - last.when < HB_DONE_S && now >= last.when - 2) {
      cls = last.ok ? "ok" : "warn"; title = "Heading restored"; keep = KEEP;
      text = rzList(last) + (last.ok ? "." : `, from a posture ${nf(last.tilt_mismatch_deg, 0)}° away from the still hold (${last.tilt_mismatch_imu || ""}).`);
    }
    const set = (id, t) => { const e = $(id); if (e.textContent !== t) e.textContent = t; };
    // Closed with its x (one click, rules in headingbar.js): stays away for these IMUs and the ones that restart with
    // them; a later restart brings it back. Closed before the 3 s stand, it still shows while the stand runs.
    hbCond = !cls ? null : title === "Heading restored" ? { group: "done:" + last.when, imus: [], waiting: false }
      : st.length ? { group: "restart", imus: st, waiting: rz.state === "waiting" }
        : { group: "jig:" + jl.stage, imus: jl.imus, waiting: false };
    const closed = !HB.visible(hbCond, Date.now() / 1000);
    el.className = "hbar " + (cls && !closed ? cls : "hidden") + (prog && why === "hold" ? " hold" : "");
    if (!cls || closed) return;
    set("hbTitle", title); set("hbText", text); set("hbKeep", keep);
    $("hbIcon").className = "ic hb-ic " + (cls === "ok" ? "ic-check" : "ic-target");
    $("hbProg").classList.toggle("hidden", !prog);
    if (prog) { $("hbBar").style.width = `${(100 * prog[0] / prog[1]).toFixed(0)}%`; set("hbLeft", `${prog[0].toFixed(1)} / ${prog[1].toFixed(0)} s`); }
    const b = $("hbNow");
    b.classList.toggle("hidden", !btn);
    if (btn) { set("hbNow", btn); b.disabled = rezeroBusy; }
  }
  // The bar's button: the server uses the last 3 s of the live stream, also while a trial records (that trial gets the
  // new offset from the restart on: align_after_restart), and applies a posture outside the gate with a warning.
  let rezeroBusy = false;
  async function rezeroNow() {
    if ((S.rezero || {}).state === "ready") {      // Start: the 3 s still stand begins now; the bar fills and finishes by itself
      audioOn();
      const j = await api("/api/spine_cal/rezero_start", {}).catch((e) => ({ failed: e.message }));
      if (j.failed) toast("Not started: " + j.failed, true);
      return;
    }
    rezeroBusy = true; renderHeading();
    const j = await api("/api/spine_cal/rezero_now", {}).catch((e) => ({ failed: e.message }));
    rezeroBusy = false;
    if (j.failed) { toast("Heading not restored: " + j.failed, true); renderHeading(); return; }
    CAL = j.cal; CAL_STALE = j.stale || []; renderCal();
    if (fr.contentWindow && fr.dataset.on === "1") fr.contentWindow.postMessage({ type: "spinecal", cal: CAL }, location.origin);
    renderHeading(); renderRecRezero();
  }
  function renderRecRezero() {
    const c = CAL || {}, st = CAL_STALE;
    const txt = !c.q0 ? "Heading: no spine calibration for this participant yet (step 3)."
      : CAL_JIGLOST.length && (S && S.spine_cal_jig_lost || {}).stage === "in_cal" ? `Heading: ${CAL_JIGLOST.join(", ")} lost the jig alignment (bar at the top).`
      : !st.length ? "Heading OK: no IMU restarted since the calibration."
      : `Heading: ${st.join(", ")} restarted. Press Start in the bar at the top (3 s still stand).`;
    const m = $("recRezeroMsg");
    if (m.textContent !== txt) { m.textContent = txt; m.title = txt; }
    m.classList.toggle("warn", st.length > 0 || CAL_JIGLOST.length > 0);
    m.classList.toggle("link", HB.isClosed() && (st.length > 0 || CAL_JIGLOST.length > 0));
  }
  $("hbNow").onclick = rezeroNow;
  $("hbClose").onclick = () => { HB.close(hbCond, Date.now() / 1000); renderHeading(); renderRecRezero(); };
  $("recRezeroMsg").onclick = () => { if (HB.isClosed()) { HB.reopen(); renderHeading(); renderRecRezero(); } };
  function showRezero(r) {
    const out = $("rezeroRes"), lvl = (v) => (v < 3 ? "good" : "warn"), lvlT = (v) => (v < 15 ? "good" : "warn");
    const rows = Object.entries(r.imus).map(([n, v]) => `<tr><td><b>${esc(n)}</b></td>` +
      (v.role === "re-zeroed" ? `<td class="mono">re-zeroed ${v.heading_deg >= 0 ? "+" : ""}${v.heading_deg.toFixed(1)}°</td>`
        : `<td class="mono ${lvl(Math.abs(v.heading_deg))}" title="IMUs that did not restart should agree with each other (under 3°)">kept · ${v.heading_deg.toFixed(1)}°</td>`) +
      `<td class="mono ${lvlT(v.tilt_mismatch_deg)}">${v.tilt_mismatch_deg.toFixed(1)}°</td></tr>`).join("");
    out.innerHTML = `<div class="restable"><table><thead><tr><th>IMU</th><th title="Heading change applied to a restarted IMU; for the others, how far their heading differs from their mean (under 3°)">heading</th>` +
      `<th title="Posture difference from the still hold left after the heading reset (tilt): under 15° keeps the heading error from tilt under 1°">tilt vs still hold</th></tr></thead><tbody>${rows}</tbody></table></div>` +
      `<p class="cap ${r.ok ? "good" : "warn"}">${r.ok ? "Heading restored" : "Heading restored, but the posture was outside the gate (tilt " + r.tilt_mismatch_deg.toFixed(1) +
        "°, limit 15°; other IMUs' heading spread " + (r.reference_spread_deg ?? 0).toFixed(1) + "°, limit 3°). It was applied because Use this posture / Re-zero now was pressed: check the spine view"} · stillest 3 s moved ${r.moved_deg}° · ` +
      `${r.trials_fixed.length ? r.trials_fixed.length + " trial(s) recorded since the restart updated" : "no earlier trials to update"}. ` +
      (r.mode === "all" ? `Every IMU had restarted, so each heading was set from its own still hold (no IMU kept its heading as the reference): ` +
        `the participant is taken as facing the way they faced in the still hold, which does not change the joint angles or kyphosis / lordosis. ` : "") +
      `A twist between sensors that differs from the still hold cannot be seen here and goes into the heading 1:1` +
      (r.mode === "all" ? " (here for every pair of sensors)." : ".") + `</p>`;
  }
  function renderCalRec() {
    const run = calRecKind(), c0 = CAL || {};
    const still = !!(c0.q0 && Object.keys(c0.q0).length) && !CAL_STALE.length;
    const free = !(S && S.rec) && !!(S && S.link && S.link.connected) && S.state === "idle";
    for (const [k, c] of Object.entries(CALREC)) {
      const b = $(c.btn), mine = run === k;
      const el = mine && S.rec ? S.rec.elapsed : 0;
      const html = !mine ? `<i class="ic ic-rec" aria-hidden="true"></i>${c.label}${c.key ? ` <kbd class="k">${c.key}</kbd>` : ""}`
        : k === "still" ? `<i class="ic ic-stop" aria-hidden="true"></i>Hold still · ${Math.max(0, calSecs - el).toFixed(0)} s`
        : `<i class="ic ic-stop" aria-hidden="true"></i>Stop · ${el.toFixed(0)} s <kbd class="k">B</kbd>`;
      if (b.innerHTML !== html) b.innerHTML = html;
      b.classList.toggle("stop", mine);
      b.disabled = !mine && (!free || (k === "bend" && !still));
    }
    if (run === "still" && S.rec.elapsed >= calSecs) calRecord("still");   // the still hold stops by itself
  }
  for (const b of $("calSecs").querySelectorAll("button")) {
    b.classList.toggle("on", +b.dataset.s === calSecs);
    b.addEventListener("click", () => renderCalRec());
  }
  $("btnCal").onclick = () => calRecord("still");
  $("btnBend").onclick = () => calRecord("bend");
  $("btnCalRec").onclick = () => calFromRec("still");
  $("btnBendRec").onclick = () => calFromRec("bend");
  $("calSrcStill").onchange = () => { $("btnCalRec").disabled = !$("calSrcStill").value; };
  $("calSrcBend").onchange = renderCal;

  // ---------------- 2 · six-face jig calibration (per board) ----------------
  const AXES = ["+x", "-x", "+y", "-y", "+z", "-z"];
  let faceHold = {}, faceWin = [], jigRef = null;
  function nearestAxis(v) {
    const n = Math.hypot(...v) || 1, u = v.map((x) => x / n);
    let best = 0;
    for (let i = 1; i < 3; i++) if (Math.abs(u[i]) > Math.abs(u[best])) best = i;
    return [(u[best] > 0 ? "+" : "-") + "xyz"[best], Math.acos(Math.min(1, Math.abs(u[best]))) * D];
  }
  function jigRunning() { return !!(S && S.rec && S.rec.name.includes("_jigcal_")); }
  function jigFrame(r, t, ext) {
    if (!ext || !jigRunning()) return;
    const n = names.length, k = names.indexOf(jigRef && names.includes(jigRef) ? jigRef : names[0]);
    if (k < 0) return;
    const e = 3 + 6 * n + 6 * k, acc = r.slice(e, e + 3), gyr = r.slice(e + 3, e + 6);
    faceWin.push([t, Math.hypot(...acc), Math.hypot(...gyr)]);
    while (faceWin.length && t - faceWin[0][0] > 0.5) faceWin.shift();
    const still = faceWin.length > 20 && Math.max(...faceWin.map((x) => x[2])) < 0.03 &&
      (Math.max(...faceWin.map((x) => x[1])) - Math.min(...faceWin.map((x) => x[1]))) < 0.3;
    const [ax, tilt] = nearestAxis(acc);
    const f = faceHold[ax] || (faceHold[ax] = { secs: 0, last: null });
    if (still && tilt < 20 && f.last != null && t - f.last < 0.1) f.secs += t - f.last;
    f.last = t;
    faceHold.cur = ax; faceHold.still = still;
  }
  function renderJigFaces() {
    const cur = faceHold.cur, done = AXES.filter((a) => faceHold[a] && faceHold[a].secs >= 15).length;
    $("jigFaces").innerHTML = `<table><thead><tr><th>face up</th><th>held still</th><th></th></tr></thead><tbody>` +
      AXES.map((a) => {
        const f = faceHold[a], s = f ? f.secs : 0;
        return `<tr><td class="mono"><b>${a}</b>${a === cur ? (faceHold.still ? ' <span class="good">· now, still</span>' : ' <span class="warn">· now, moving</span>') : ""}</td>` +
          `<td class="mono ${s >= 15 ? "good" : s > 0 ? "warn" : ""}">${s.toFixed(0)} s</td><td>${s >= 15 ? '<span class="st good"><i class="ic ic-check" aria-hidden="true"></i></span>' : ""}</td></tr>`;
      }).join("") + `</tbody></table><p class="cap">Face = the axis of ${esc(jigRef || names[0] || "the first IMU")} that points up. ` +
      `<span class="${done === 6 ? "good" : ""}">${done} of 6 faces done${done === 6 ? ": stop and analyse" : ""}.</span></p>`;
  }
  function renderJigRec() {
    const run = jigRunning(), r = S.rec;
    $("btnJigRec").innerHTML = run ? `<i class="ic ic-stop" aria-hidden="true"></i>Stop six-face trial` : `<i class="ic ic-rec" aria-hidden="true"></i>Record six-face trial`;
    $("btnJigRec").classList.toggle("stop", run);
    $("btnJigRec").disabled = (!run && (S.state !== "idle" || !(S.link && S.link.connected))) || (!!r && !run);
    $("btnJigAnalyze").disabled = !!r;
    $("jigRecInfo").textContent = run ? `recording ${r.name} · ${r.elapsed.toFixed(0)} s · hold each face still ≥ 15 s, then turn the jig` :
      S.extras ? "accelerometer + gyroscope streaming" : "";
    const up = S.board && +S.board.up_s;
    $("warmup").innerHTML = up ? `· board on for ${Math.floor(up / 60)} min${up >= 600 ? ' <i class="ic ic-check" aria-hidden="true"></i>' : ""}` : "";
    if (run || Object.keys(faceHold).length) renderJigFaces();
    else if (!$("jigFaces").innerHTML) $("jigFaces").innerHTML = '<p class="cap">Starts with the recording.</p>';
  }
  $("btnJigRec").onclick = async () => {
    if (jigRunning()) {
      const j = await tryApi("/api/stop", {});
      if (j && j.summary) { toast(`Saved ${j.summary.name}: ${j.summary.frames} frames. Analysing…`); loadFiles(); setTimeout(analyseJig, 600); }
      return;
    }
    const w = who();
    faceHold = {}; faceWin = []; jigRef = names.find((n) => S.pods.find((p) => p.name === n && p.ok)) || names[0];
    const tr = await api(`/api/next_trial?date=${encodeURIComponent(w.date)}&subject=${encodeURIComponent(w.subject)}&task=jigcal`).catch(() => ({ trial: 1 }));
    const j = await tryApi("/api/start", { ...w, task: "jigcal", task_name: "Six-face jig calibration", trial: tr.trial, extras: true });
    if (j) toast(`Recording ${j.name}: hold each of the 6 faces still ≥ 15 s`);
  };
  async function analyseJig() {
    const w = who();
    $("jigCalRes").innerHTML = '<p class="cap">Analysing…</p>';
    const j = await tryApi("/api/jigcal", { date: w.date, subject: w.subject });
    if (!j) { $("jigCalRes").innerHTML = '<p class="cap">No result.</p>'; return; }
    renderJigCal(j);
  }
  $("btnJigAnalyze").onclick = analyseJig;
  function renderJigCal(j) {
    const o = j && j.result;
    $("jigCalPill").textContent = !o ? "NOT DONE" : o.ok ? "OK" : "CHECK";
    $("jigCalPill").className = "pill " + (!o ? "" : o.ok ? "ok" : "warn");
    markFlow("sensorcal", !!(o && o.ok));
    if (!o) {
      $("jigCalRes").innerHTML = j && j.rel ? `<p class="cap">Latest jig recording ${esc(j.rel)} is not analysed yet: press Analyse latest.</p>` : '<p class="cap">No analysis yet.</p>';
      return;
    }
    const f3 = (a, d = 3) => (a ? a.map((v) => (+v).toFixed(d)).join(", ") : "—");
    const rows = Object.entries(o.imus || {}).map(([n, r]) => {
      const a = r.accel, g = r.gyro || {};
      const mt = (o.mounting || {})[n], turned = mt && mt.startsWith("turned");
      return `<tr><td><b>${esc(n)}</b>${n === o.reference ? ' <span class="hint">ref</span>' : turned ? ` <span class="hint" title="${esc(mt)}"><i class="ic ic-rotate" aria-hidden="true"></i> ${esc(mt.replace(/^turned (\d+) deg about (\w).*/, "$1° $2"))}</span>` : ""}</td>` +
        `<td class="mono">${f3(g.bias_dps)}</td><td class="mono">${a ? f3(a.bias_ms2) : "—"}</td>` +
        `<td class="mono">${a ? f3(a.scale_error_pct, 2) : "—"}</td><td class="mono">${a ? (+a.misalignment_deg).toFixed(2) + "°" : "—"}</td>` +
        `<td class="mono">${a ? (+a.residual_rms_ms2).toFixed(4) : "—"}</td></tr>`;
    }).join("");
    const pairs = Object.entries(o.pairs || {}).map(([k, v]) => `${esc(k)} ${(+v.angle_deg).toFixed(2)}°`).join(" · ");
    const age = o.when ? Math.round((Date.now() - new Date(o.when.replace(" ", "T"))) / 86400000) : null;
    $("jigCalRes").innerHTML = (j.other ? `<p class="cap">Newest result for these boards, from <span class="mono">${esc(j.rel.split("/").slice(0, 2).join("/"))}</span>` +
      `${age != null ? ` · ${age === 0 ? "today" : age + " day" + (age > 1 ? "s" : "") + " ago"}` : ""}: no need to repeat it per participant.` +
      `${age > 7 ? ' <span class="warn">Over a week old: record it again.</span>' : ""}</p>` : "") +
      `<table><thead><tr><th>IMU</th><th>gyro bias °/s</th><th>acc bias m/s²</th><th>scale err %</th><th>axis misalign.</th><th>fit resid.</th></tr></thead>` +
      `<tbody>${rows}</tbody></table><p class="cap"><span class="${o.ok ? "good" : "warn"}">${o.ok ? '<i class="ic ic-check" aria-hidden="true"></i> complete' : "! " + esc((o.problems || []).join("; "))}</span>` +
      ` · faces ${esc((o.poses_found || []).join(" "))}${pairs ? " · sensor-to-sensor: " + pairs : ""} · <span class="mono">${esc(j.rel)}/jig_calibration.json</span> · ${esc(o.when || "")}</p>` +
      ((o.recordings || []).length > 1 ? `<p class="cap">Faces combined from ${o.recordings.length} recordings of this jig session (last hour): ` +
        Object.entries(o.faces_from || {}).map(([f, r]) => `<span class="mono">${esc(f)}</span> ${esc(r.replace(/^.*_jigcal_/, ""))}`).join(" · ") +
        ". Missing faces can be added with another short recording.</p>" : "");
  }

  // ---------------- spine panel (left, wide screens, Task recording only) ----------------
  const mq = matchMedia("(min-width: 1280px)"), fr = $("spineFrame");   // = the three-column Task recording layout (app.css)
  function spineApply() {
    const want = mq.matches && ROUTE === "record" && !imuOff();
    if (want && fr.dataset.on !== "1") { fr.dataset.on = "1"; fr.src = "/spine?embed=1"; }
    else if (!want && fr.dataset.on === "1") { fr.dataset.on = "0"; fr.src = "about:blank"; }
  }
  mq.addEventListener("change", spineApply);
  const opt = (k, d) => { try { const v = localStorage.getItem(k); return v == null ? d : JSON.parse(v); } catch { return d; } };
  const put = (k, v) => { try { localStorage.setItem(k, JSON.stringify(v)); } catch { /* private mode */ } };
  const send = (o) => { if (fr.dataset.on === "1" && fr.contentWindow) fr.contentWindow.postMessage({ type: "spineopt", ...o }, location.origin); };
  function syncTools() {
    const view = opt("spineView", "iso");
    for (const b of $("spView").querySelectorAll("button")) b.classList.toggle("on", b.dataset.v === view);
    $("spRibs").checked = opt("showRibs", true); $("spTrail").checked = opt("showTrail", false);
    $("spAxes").checked = opt("showAxes", true);
  }
  syncTools();
  for (const b of $("spView").querySelectorAll("button")) b.onclick = () => { put("spineView", b.dataset.v); syncTools(); send({ view: b.dataset.v }); };
  $("spRibs").onchange = () => { put("showRibs", $("spRibs").checked); send({ ribs: $("spRibs").checked }); };
  $("spTrail").onchange = () => { put("showTrail", $("spTrail").checked); send({ trail: $("spTrail").checked }); };
  $("spAxes").onchange = () => { put("showAxes", $("spAxes").checked); send({ axes: $("spAxes").checked }); };
  fr.addEventListener("load", () => send({ view: opt("spineView", "iso") }));

  // ---------------- keys ----------------
  document.addEventListener("keydown", (e) => {
    const typing = /^(INPUT|TEXTAREA|SELECT)$/.test(document.activeElement.tagName);
    if (e.key === "Escape") { document.activeElement.blur(); $("keysHelp").classList.add("hidden"); return; }
    if (typing || e.ctrlKey || e.altKey || e.metaKey) return;
    if (e.code === "Space" && ROUTE === "record") { e.preventDefault(); if (!e.repeat) toggleRec(); }
    else if (e.key === "m" || e.key === "M") marker();
    else if ((e.key === "z" || e.key === "Z") && !imuOff()) zeroAll();
    else if ((e.key === "c" || e.key === "C") && ROUTE === "cal") $("btnCal").click();
    else if ((e.key === "b" || e.key === "B") && ROUTE === "cal") $("btnBend").click();
    else if (e.key === "1" && !imuOff()) $("foldImu").querySelector(".foldhead").click();
    else if (e.key === "2") $("foldLog").querySelector(".foldhead").click();
    else if (e.key === "?") $("keysHelp").classList.toggle("hidden");
    else if (e.key === "s" || e.key === "S") { e.preventDefault(); openDrawer(!$("drawer").classList.contains("open")); }
  });
  $("btnKeys").onclick = () => $("keysHelp").classList.toggle("hidden");
  $("keysHelp").onclick = (e) => { if (e.target === $("keysHelp")) $("keysHelp").classList.add("hidden"); };

  // ---------------- stream ----------------
  let lastDump = null, wasRec = false, lastListT = 0;
  function connectStream() {
    const es = openStream();
    es.onmessage = (ev) => {
      const m = JSON.parse(ev.data);
      if (m.s) {
        const first = !S;
        S = m.s;
        const pods = S.pods.map((p) => p.name);
        if (pods.join() !== names.join()) { names = pods; buildPods(); jigRefOptions(); }
        if (first) route();
        renderStatus();
        window.dispatchEvent(new CustomEvent("imustate", { detail: S }));   // mvc.js (steps 3 and 5)
        const dj = JSON.stringify(S.last_dump);
        if (dj !== lastDump) { if (lastDump !== null) loadFiles(); lastDump = dj; }
        if (wasRec !== !!S.rec) { refreshTrial(); loadFiles(); }
        wasRec = !!S.rec;
        if (S.dump && Date.now() - lastListT > 1500) { lastListT = Date.now(); renderFiles(); }
      }
      if (m.f && m.f.length) onRows(m.f);
      if (m.e && m.e.length) onEmg(m.e);
      if (m.log) addLog(m.log);
      if (m.b) onBeep(m.b);
    };
    es.onerror = () => { $("connDot").className = "dot"; $("connText").textContent = "Server offline (start.bat)"; };
  }

  Theme.mountPicker($("themePicker"));
  FlowNav.mount($("flowNav"), "connect");
  loadTasks();
  loadInfo();
  loadSpineCal();
  loadFiles();
  buildPods();
  connectStream();
})();
