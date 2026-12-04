// Step 5 · MVC / RVC (EMG only, after the task trials): cued contractions for EMG normalization (server side: host/mvc.py).
// Protocol table (editable, settings.json "mvc"), one cued rep at a time (ready -> go -> relax), the reps of this
// participant with their values per sensor, and the references (normalization.json). The live EMG traces are the
// EMG fold of app.js, moved into this page's slot. State comes from app.js's stream ("imustate" event, S.mvc).
(function () {
  "use strict";
  const $ = (id) => document.getElementById(id);
  const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  const LS = {
    get(k, d) { try { const v = localStorage.getItem("wl." + k); return v == null ? d : JSON.parse(v); } catch { return d; } },
    set(k, v) { try { localStorage.setItem("wl." + k, JSON.stringify(v)); } catch { /* private mode */ } },
  };
  if (!$("mvStart")) return;
  let OV = null;                        // GET /api/mvc: cfg, trials, references, next_rep
  let ST = null;                        // S.mvc from the stream
  let EMGS = null;                      // S.emg
  let BUSY = false;                     // a task recording is starting / running / stopping
  let EDIT = null;                      // protocol rows while editing
  let lastEnd = null;                   // t_end of the last finished rep seen
  let clockOff = 0;                     // server now - browser now (s)
  let prevPhase = "idle";
  const nf = (v, d = 3) => (v == null || !isFinite(v) ? "—" : (+v).toFixed(d));
  const who = () => {
    const d = $("date").value || new Date().toISOString().slice(0, 10);
    return { date: d.replace(/-/g, "").slice(2), subject: ($("subject").value || "").trim() || "sub01" };
  };
  function toast(text, bad) {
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

  // ---------------- beeps (WebAudio) ----------------
  let AC = null;
  $("mvBeep").checked = LS.get("mvcBeep", true);
  $("mvBeep").onchange = () => LS.set("mvcBeep", $("mvBeep").checked);
  function beep(hz, ms) {
    if (!$("mvBeep").checked) return;
    try {
      AC = AC || new (window.AudioContext || window.webkitAudioContext)();
      const o = AC.createOscillator(), g = AC.createGain();
      o.frequency.value = hz; o.connect(g); g.connect(AC.destination);
      const t = AC.currentTime;
      g.gain.setValueAtTime(0.0001, t); g.gain.exponentialRampToValueAtTime(0.25, t + 0.01);
      g.gain.exponentialRampToValueAtTime(0.0001, t + ms / 1000);
      o.start(t); o.stop(t + ms / 1000 + 0.02);
    } catch { /* no audio */ }
  }

  // ---------------- load ----------------
  async function load() {
    const w = who();
    const j = await tryApi(`/api/mvc?date=${encodeURIComponent(w.date)}&subject=${encodeURIComponent(w.subject)}`);
    if (!j) return;
    OV = j;
    renderTests(); renderTrials(); renderRefs(); if (!EDIT) renderProto(); renderRun(); renderRest();
  }
  for (const id of ["date", "subject"]) $(id).addEventListener("change", () => { $("mvRep").value = ""; load(); });
  window.addEventListener("hashchange", () => { if (location.hash === "#mvc" || location.hash.startsWith("#cal")) load(); });

  // ---------------- test picker ----------------
  const tests = () => (OV ? OV.cfg.protocol : []);
  const testOf = (k) => tests().find((t) => t.key === k);
  function renderTests() {
    const sel = $("mvTest"), cur = sel.value || LS.get("mvcTest", "");
    sel.innerHTML = tests().map((t) => {
      const n = (OV.next_rep[t.key] || 1) - 1;
      return `<option value="${esc(t.key)}">${esc(t.kind)} · ${esc(t.name)} (${Math.min(n, t.reps)}/${t.reps})</option>`;
    }).join("");
    sel.value = testOf(cur) ? cur : (tests()[0] || {}).key || "";
    testInfo();
  }
  function testInfo() {
    const t = testOf($("mvTest").value);
    if (!t) { $("mvTestInfo").textContent = ""; return; }
    LS.set("mvcTest", t.key);
    const next = OV.next_rep[t.key] || 1;
    if (document.activeElement !== $("mvRep")) $("mvRep").value = next;
    $("mvTestInfo").innerHTML = `<b>${esc(t.kind)}</b> · ${esc(t.muscles || "—")} · hold ${t.hold_s} s · ${t.reps} reps · rest ${t.rest_s} s` +
      (t.note ? `<br>${esc(t.note)}` : "") + (next > t.reps ? `<br><span class="mv-done">All ${t.reps} reps done: an extra rep is fine if one was poor.</span>` : "");
    const w = who();
    $("mvPath").textContent = `data/${w.date}/${w.subject}/mvc_rvc/${w.subject}_${t.kind.toLowerCase()}-${t.key}_rep${String(+$("mvRep").value || next).padStart(2, "0")}/`;
  }
  $("mvTest").onchange = () => { $("mvRep").value = ""; testInfo(); renderRun(); };
  $("mvRep").oninput = testInfo;

  // ---------------- run ----------------
  const manual = () => !OV || !OV.cfg.params || OV.cfg.params.manual !== 0;
  let stopping = false;
  async function stopRep() {                    // manual rep: Stop keeps the recording
    if (stopping || !(ST && ST.run && ST.run.manual && ST.run.phase === "go")) return;
    stopping = true;
    await tryApi("/api/mvc/stop", {});
    setTimeout(() => { stopping = false; }, 800);
  }
  async function start() {
    if (ST && ST.run) return stopRep();          // the same button / Space stops a manual rep
    if (!OV) return;
    const t = testOf($("mvTest").value);
    if (!t) return;
    const rest = restLeft();
    if (!manual() && rest > 1 && !confirm(`Rest time is not over yet (${Math.ceil(rest)} s left). Start anyway?`)) return;
    try { AC = AC || new (window.AudioContext || window.webkitAudioContext)(); AC.resume(); } catch { /* no audio */ }
    const w = who();
    $("mvStart").disabled = true;
    const j = await tryApi("/api/mvc/start", { date: w.date, subject: w.subject, test: t.key, rep: +$("mvRep").value || undefined });
    if (!j) { $("mvStart").disabled = false; return; }
    if (!(EMGS && EMGS.running)) toast("Starting the Trigno stream (~3 s). Turn on Live view to skip this wait.");
  }
  $("mvStart").onclick = start;
  $("mvAbort").onclick = () => tryApi("/api/mvc/abort", {});
  document.addEventListener("keydown", (e) => {
    if (document.body.dataset.route !== "mvc" || e.code !== "Space" || e.repeat) return;
    if (/^(INPUT|TEXTAREA|SELECT|BUTTON)$/.test(document.activeElement.tagName) || e.ctrlKey || e.altKey || e.metaKey) return;
    e.preventDefault();
    start();
  });
  function restLeft() {
    if (!ST || !ST.last || !ST.last.t_end || ST.last.aborted || ST.last.error) return 0;
    return ST.last.t_end + (ST.last.rest_s || 0) - (Date.now() / 1000 + clockOff);
  }
  const WORDS = { starting: "Starting EMG…", ready: "Get ready", go: "CONTRACT", relax: "Relax", saving: "Saving…" };
  // manual reps (default): Start rep begins the recording, Stop rep ends it; no automatic ready / hold / relax timing
  let tickN = null;
  function renderRun() {
    const r = ST && ST.run, cue = $("mvCue");
    let phase = r ? r.phase : "idle", word = "", sub = "", frac = 0;
    if (r) {
      const left = r.left_s != null ? Math.max(0, r.left_s - (Date.now() / 1000 + clockOff - ST.now)) : null;
      const dur = { ready: r.pre_s, go: r.hold_s, relax: r.post_s }[phase];
      word = WORDS[phase] || phase;
      if (phase === "ready" && left != null) word = `Get ready · ${Math.ceil(left)}`;
      if (phase === "go" && left != null) word = `CONTRACT · ${Math.ceil(left)}`;
      if (phase === "go" && r.manual) {             // manual: elapsed time, the protocol's hold as a guide only
        const el = Math.max(0, r.elapsed_s + (Date.now() / 1000 + clockOff - ST.now));
        word = `RECORDING · ${el.toFixed(1)} s`;
      }
      sub = `${r.kind} · ${r.test_name} · rep ${r.rep}/${r.reps}` + (r.manual && phase === "go" ? ` · press Stop when done (guide: ${r.hold_s} s)` : "");
      frac = dur && left != null ? 1 - left / dur : phase === "saving" ? 1 : 0;
      if (r.manual && phase === "go") frac = Math.min(1, Math.max(0, r.elapsed_s + (Date.now() / 1000 + clockOff - ST.now)) / (r.hold_s || 5));
      if (phase === "ready" && left != null && left <= 3) {         // countdown ticks
        const n = Math.ceil(left);
        if (n !== tickN && n > 0) { tickN = n; beep(660, 90); }
      }
    } else {
      const rest = restLeft();
      if (rest > 0) {
        phase = "rest"; word = `Rest · ${Math.floor(rest / 60)}:${String(Math.ceil(rest) % 60).padStart(2, "0")}`;
        frac = 1 - rest / (ST.last.rest_s || 1);
        sub = `next: ${($("mvTest").selectedOptions[0] || {}).text || ""}`;
      } else {
        const l = ST && ST.last;
        word = !EMGS || !EMGS.cfg ? "—" : "Ready to start";
        sub = l ? (l.error ? `last rep: ${l.error}` : l.aborted ? "last rep aborted" : `last: ${l.kind} ${l.test} rep ${l.rep} saved`) : "";
        if (l && l.error) phase = "error";
      }
    }
    if (phase !== prevPhase) {
      const seq = window.emgSeq ? window.emgSeq() : null;   // shade this phase on the live EMG traces (app.js)
      if (seq != null) {
        const M = (window.EMGMARKS = window.EMGMARKS || []);
        M.push({ seq, phase });
        if (M.length > 40) M.splice(0, M.length - 40);
      }
      if (phase === "go") beep(1320, 350);
      if (phase === "relax") beep(440, 350);
      if (phase !== "ready") tickN = null;
      prevPhase = phase;
    }
    cue.dataset.phase = phase;
    $("mvWord").textContent = word;
    $("mvSub").textContent = sub;
    $("mvBar").style.width = `${Math.round(Math.max(0, Math.min(1, frac)) * 100)}%`;
    const running = !!r;
    const canStop = running && r.manual && phase === "go";
    $("mvStart").disabled = (running && !canStop) || BUSY || !OV || !tests().length;
    const lab = canStop ? '<i class="ic ic-stop" aria-hidden="true"></i>Stop rep <kbd class="k">Space</kbd>' : '<i class="ic ic-play" aria-hidden="true"></i>Start rep <kbd class="k">Space</kbd>';
    if ($("mvStart").innerHTML !== lab) $("mvStart").innerHTML = lab;
    $("mvStart").classList.toggle("stop", canStop);
    $("mvAbort").disabled = !running || phase === "saving";
    $("mvTest").disabled = running; $("mvRep").disabled = running;
    $("mvEdit").disabled = running;
    // EMG status pill
    const m = EMGS, pill = $("mvEmgPill");
    const act = m && m.sensors ? m.sensors.filter((s) => s.paired && s.active).length : 0;
    const [cls, txt] = !m ? ["", "—"] : BUSY ? ["warn", "TASK RECORDING"] : running ? ["rec", "REC EMG"]
      : m.busy ? ["warn", "CONNECTING"] : !m.connected ? ["warn", "EMG NOT CONNECTED"] : !act ? ["bad", "NO SENSORS"]
      : m.running ? ["ok", `${act} SENSORS · LIVE`] : ["ok", `${act} SENSORS`];
    pill.className = "pill " + cls; pill.textContent = txt;
    pill.title = !m || m.connected ? "" : "Start connects the Trigno SDK (Settings → Delsys EMG)";
  }
  setInterval(() => { const r = document.body.dataset.route; if (r === "mvc") renderRun(); else if (r === "cal") renderRestRun(); }, 100);

  window.addEventListener("imustate", (e) => {
    const S = e.detail;
    ST = S.mvc; EMGS = S.emg;
    BUSY = !!S.rec || ["starting", "stopping", "recording"].includes(S.state);
    if (ST) clockOff = ST.now - Date.now() / 1000;
    const end = ST && ST.last ? ST.last.t_end : null;
    if (lastEnd === null) lastEnd = end || 0;          // first status: what was there before this page opened
    else if (end && end !== lastEnd) {
      lastEnd = end;
      {
        const l = ST.last;
        if (l.error) toast(`${l.kind} ${l.test} rep ${l.rep}: ${l.error}`, true);
        load().then(() => advance(l));
      }
    }
    if (OV === null && !load.pending) { load.pending = true; load(); }
    autoLive();
  });
  // the EMG traces are the main view of this page: start the Trigno live view once per visit (the user can stop it)
  let liveTried = false;
  window.addEventListener("hashchange", () => { if (location.hash === "#mvc") { liveTried = false; autoLive(); } });
  function autoLive() {
    if (liveTried || document.body.dataset.route !== "mvc" || !EMGS || !EMGS.connected || EMGS.monitor || EMGS.busy || BUSY || (ST && ST.run)) return;
    liveTried = true;
    tryApi("/api/emg/live", { on: true });
  }
  function advance(l) {                       // all reps of this test done: go on to the next test
    if (!OV || l.error || l.aborted) return;
    const t = testOf(l.test);
    if (t && (OV.next_rep[t.key] || 1) > t.reps && $("mvTest").value === t.key) {
      const i = tests().indexOf(t), nxt = tests().slice(i + 1).find((x) => (OV.next_rep[x.key] || 1) <= x.reps);
      if (nxt) { $("mvTest").value = nxt.key; $("mvRep").value = ""; testInfo(); }
    }
  }

  // ---------------- repetitions ----------------
  function sensorsOf(trials) {
    const out = [];
    for (const t of trials) for (const k of Object.keys(((t.result || {}).sensors) || {})) if (!out.includes(k)) out.push(k);
    return out;
  }
  function renderTrials() {
    const tr = OV.trials, box = $("mvTrials");
    $("mvTrialPill").textContent = String(tr.length);
    if (!tr.length) { box.innerHTML = `<div class="empty">No reps yet. Pick a test and press Start rep.</div>`; return; }
    const sens = sensorsOf(tr);
    const head = `<tr><th>Use</th><th>Test</th><th>Rep</th><th>Time</th>${sens.map((s) => `<th class="num" title="MVC: peak moving-window RMS · RVC: mean RMS over the hold">${esc(s)} mV</th>`).join("")}<th title="EMG onset after the go cue (50 ms RMS passes half the peak), per sensor">Onset s</th><th>Note</th></tr>`;
    const rows = tr.slice().reverse().map((t) => {
      const R = (t.result || {}).sensors || {};
      const off = t.excluded || t.aborted;
      const onset = sens.map((s) => R[s] && R[s].onset_s != null ? nf(R[s].onset_s, 2) : "—").join(" / ");
      const note = t.aborted ? "aborted" : t.error ? esc(t.error) : sens.some((s) => R[s] && R[s].onset_s != null && R[s].onset_s < -0.1) ? "started before go" : "";
      return `<tr class="${off ? "mv-off" : ""}"><td><input type="checkbox" data-rel="${esc(t.rel)}" ${off ? "" : "checked"} ${t.aborted ? "disabled" : ""} aria-label="Use this rep"></td>` +
        `<td><span class="mv-kind ${t.kind.toLowerCase()}">${esc(t.kind)}</span> ${esc(t.name)}</td><td>${t.rep}</td><td class="mono">${esc((t.created || "").slice(11, 19))}</td>` +
        sens.map((s) => { const v = R[s]; return `<td class="num mono" title="${v ? `baseline ${nf(v.baseline_mV, 4)} mV · ${v.ratio ?? "—"}× baseline` : ""}">${v ? nf(v.value_mV, 3) : "—"}</td>`; }).join("") +
        `<td class="mono">${onset}</td><td class="mv-note">${note}</td></tr>`;
    }).join("");
    box.innerHTML = `<table><thead>${head}</thead><tbody>${rows}</tbody></table>`;
  }
  $("mvTrials").addEventListener("change", async (e) => {
    const x = e.target.closest("input[data-rel]"); if (!x) return;
    const j = await tryApi("/api/mvc/exclude", { rel: x.dataset.rel, excluded: !x.checked });
    if (!j) x.checked = !x.checked;
    load();
  });

  // ---------------- references ----------------
  function renderRefs() {
    const ref = OV.references, sens = Object.keys(ref.sensors || {}), box = $("mvRefs");
    const w = who();
    $("mvRefPath").textContent = OV.saved ? `data/${w.date}/${w.subject}/mvc_rvc/normalization.json · .csv` : "";
    $("mvRefsEmpty").hidden = !!sens.length;
    const nMvc = sens.filter((s) => ref.sensors[s].mvc_mV != null).length;
    const rvcKeys = [...new Set(sens.flatMap((s) => Object.keys(ref.sensors[s].rvc || {})))];
    const pill = $("mvRefPill");
    pill.className = "pill " + (nMvc && rvcKeys.length ? "ok" : sens.length ? "warn" : "");
    pill.textContent = !sens.length ? "NONE" : `${nMvc ? "MVC" : ""}${nMvc && rvcKeys.length ? " + " : ""}${rvcKeys.length ? "RVC" : ""}` || "—";
    if (!sens.length) { box.innerHTML = ""; $("mvFlags").innerHTML = ""; return; }
    const tname = (k) => (testOf(k) || {}).name || k;
    const hasRest = sens.some((s) => ref.sensors[s].rest_mV != null);
    box.innerHTML = `<table><thead><tr><th>Sensor</th><th class="num">MVC</th><th>from</th>${rvcKeys.map((k) => `<th class="num" title="${esc(tname(k))}">RVC ${esc(k)}</th>`).join("")}${hasRest ? '<th class="num" title="Resting baseline (EMG offset, step 3 · Calibration)">Rest</th>' : ""}</tr></thead><tbody>` +
      sens.map((s) => {
        const r = ref.sensors[s], f = r.mvc_from || {};
        return `<tr><th>${esc(s)}</th><td class="num mono"><b>${nf(r.mvc_mV, 3)}</b></td><td class="mono">${f.test ? `${esc(f.test)} #${f.rep}` : "—"}</td>` +
          rvcKeys.map((k) => `<td class="num mono" title="${r.rvc[k] ? `mean of ${r.rvc[k].n} rep(s)` : ""}">${r.rvc[k] ? nf(r.rvc[k].mean_mV, 3) : "—"}</td>`).join("") +
          (hasRest ? `<td class="num mono">${nf(r.rest_mV, 4)}</td>` : "") + "</tr>";
      }).join("") + "</tbody></table>";
    $("mvFlags").innerHTML = (ref.flags || []).map((f) => `<li>${esc(f.sensor)} · ${esc(f.test.replace(":", " "))}: reps differ by ${f.spread_pct}% (&gt; ${ref.params.spread_pct}%)</li>`).join("");
  }

  // ---------------- protocol ----------------
  const COLS = [["kind", "Kind", "sel"], ["name", "Test", "text"], ["muscles", "Muscles", "text"], ["reps", "Reps", "num"],
    ["hold_s", "Hold s", "num"], ["rest_s", "Rest s", "num"], ["note", "Instructions", "text"]];
  const PARAMS = [["window_s", "MVC window s", "moving-window RMS for the MVC peak (Vera-Garcia et al. 2010: 0.5 s)"],
    ["rvc_trim_s", "RVC trim s", "left out at the start and the end of an RVC recording"],
    ["spread_pct", "Flag spread %", "flag a test whose reps differ by more than this (lab default)"]];
  function renderProto() {
    const rows = EDIT || tests(), ed = !!EDIT;
    for (const id of ["mvAdd", "mvCancel", "mvSave"]) $(id).classList.toggle("hidden", !ed);
    $("mvEdit").classList.toggle("hidden", ed);
    const cell = (r, i, [k, , type]) => {
      if (!ed) return `<td class="${type === "num" ? "num mono" : k === "note" ? "mv-note" : ""}">${k === "kind" ? `<span class="mv-kind ${r.kind === "MVC" ? "mvc" : "rvc"}">${r.kind}</span>` : esc(r[k])}</td>`;
      if (type === "sel") return `<td><select data-i="${i}" data-k="${k}">${["MVC", "RVC"].map((x) => `<option${x === r[k] ? " selected" : ""}>${x}</option>`).join("")}</select></td>`;
      return `<td><input data-i="${i}" data-k="${k}" ${type === "num" ? 'type="number" step="any" class="mv-numin"' : ""} value="${esc(r[k] ?? "")}"></td>`;
    };
    $("mvProto").innerHTML = `<table class="${ed ? "mv-editing" : ""}"><thead><tr>${COLS.map(([, l, t]) => `<th class="${t === "num" ? "num" : ""}">${l}</th>`).join("")}${ed ? "<th></th>" : ""}</tr></thead><tbody>` +
      rows.map((r, i) => `<tr>${COLS.map((c) => cell(r, i, c)).join("")}${ed ? `<td><button class="btn small ghost iconly" data-del="${i}" title="Remove this test" aria-label="Remove"><i class="ic ic-x" aria-hidden="true"></i></button></td>` : ""}</tr>`).join("") +
      "</tbody></table>";
    const p = (OV && OV.cfg.params) || {};
    $("mvParams").innerHTML = PARAMS.map(([k, l, tip]) =>
      `<label title="${esc(tip)}">${l}<input data-p="${k}" type="number" step="any" class="mv-numin" value="${p[k] ?? ""}" ${ed ? "" : "disabled"}></label>`).join("");
  }
  $("mvEdit").onclick = () => { EDIT = tests().map((t) => Object.assign({}, t)); renderProto(); };
  $("mvCancel").onclick = () => { EDIT = null; renderProto(); };
  $("mvAdd").onclick = () => { EDIT.push({ key: "", kind: "MVC", name: "", muscles: "", reps: 3, hold_s: 5, rest_s: 60, note: "" }); renderProto(); };
  $("mvProto").addEventListener("input", (e) => {
    const x = e.target; if (!EDIT || x.dataset.i == null) return;
    const r = EDIT[+x.dataset.i]; r[x.dataset.k] = x.type === "number" ? (x.value === "" ? "" : +x.value) : x.value;
    if (x.dataset.k === "name" && !testOf(r.key)) r.key = "";        // a new row: the key follows the name
  });
  $("mvProto").addEventListener("change", (e) => { const x = e.target; if (EDIT && x.tagName === "SELECT") EDIT[+x.dataset.i][x.dataset.k] = x.value; });
  $("mvProto").addEventListener("click", (e) => { const b = e.target.closest("[data-del]"); if (b && EDIT) { EDIT.splice(+b.dataset.del, 1); renderProto(); } });
  $("mvSave").onclick = async () => {
    const params = {};
    for (const x of $("mvParams").querySelectorAll("input[data-p]")) params[x.dataset.p] = +x.value;
    const j = await tryApi("/api/mvc/cfg", { protocol: EDIT, params });
    if (!j) return;
    EDIT = null; toast("Protocol saved"); load();
  };

  // ---------------- step 3 · Calibration: EMG offset (resting baseline, test "rest") ----------------
  let erSecs = LS.get("erSecs", 10);
  for (const b of $("erSecs").querySelectorAll("button")) {
    b.classList.toggle("on", +b.dataset.s === erSecs);
    b.onclick = () => { erSecs = +b.dataset.s; LS.set("erSecs", erSecs); for (const x of $("erSecs").querySelectorAll("button")) x.classList.toggle("on", x === b); };
  }
  $("erStart").onclick = async () => {
    if (ST && ST.run) return;
    const w = who();
    $("erStart").disabled = true;
    const j = await tryApi("/api/mvc/start", { date: w.date, subject: w.subject, test: "rest", hold_s: erSecs });
    if (!j) { $("erStart").disabled = false; return; }
    if (!(EMGS && EMGS.running)) toast("Starting the Trigno stream (~3 s)…");
  };
  $("erAbort").onclick = () => tryApi("/api/mvc/abort", {});
  function renderRestRun() {
    const r = ST && ST.run, mine = r && r.kind === "REST";
    $("erStart").disabled = !!r || BUSY;
    $("erAbort").disabled = !mine || r.phase === "saving";
    $("erSecs").classList.toggle("disabled", !!r);
    $("erProg").classList.toggle("hidden", !mine);
    if (!mine) return;
    const left = r.left_s != null ? Math.max(0, r.left_s - (Date.now() / 1000 + clockOff - ST.now)) : null;
    const txt = { starting: "Starting EMG…", ready: "Relax…", go: `Relax, stay still · ${left != null ? Math.ceil(left) : ""} s`, relax: "Done", saving: "Saving…" }[r.phase] || r.phase;
    $("erLeft").textContent = txt;
    $("erBar").style.width = `${r.phase === "go" && left != null ? Math.round((1 - left / r.hold_s) * 100) : r.phase === "relax" || r.phase === "saving" ? 100 : 0}%`;
  }
  function renderRest() {
    if (!OV) return;
    const ref = OV.references, sens = Object.keys(ref.sensors || {}).filter((s) => ref.sensors[s].rest_mV != null);
    const rest = OV.trials.filter((t) => t.kind === "REST");
    const pill = $("erPill");
    pill.className = "pill " + (sens.length ? "ok" : "");
    pill.textContent = sens.length ? "DONE" : "NOT DONE";
    const last = rest.filter((t) => !t.excluded && !t.aborted).pop();
    const w = who();
    $("erPath").textContent = last ? `${last.rel}/ · ${rest.length} recording(s); exclude one on step 5's Repetitions table` : `data/${w.date}/${w.subject}/mvc_rvc/${w.subject}_rest_repNN/`;
    $("erRes").innerHTML = !sens.length ? "" : `<table><thead><tr><th>Sensor</th><th class="num mv-nocase">Rest RMS (µV)</th><th class="num">% of MVC</th><th class="num">n</th></tr></thead><tbody>` +
      sens.map((s) => { const r = ref.sensors[s]; return `<tr><th>${esc(s)}</th><td class="num mono">${nf(r.rest_mV * 1000, 1)}</td><td class="num mono">${r.mvc_mV ? nf((100 * r.rest_mV) / r.mvc_mV, 1) : "—"}</td><td class="num mono">${r.rest_n}</td></tr>`; }).join("") + "</tbody></table>";
  }

  load();
})();
