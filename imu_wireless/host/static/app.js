// IMU Wireless main page: 1 Connect · 2 Session · 3 Participant · 4 Calibration (spine page) · 5 Record.
// Live data come from /api/stream (one connection shared by all tabs, stream.js): rows
// [t_us, "F", frame, then per IMU ok, fresh, w, x, y, z]; "s" = server status, "log" = new log lines.
(function () {
  const $ = (id) => document.getElementById(id);
  const D = 180 / Math.PI;
  const H = 10;                                   // plot window, s
  let S = null;                                   // last status
  let names = [];
  const live = {};                                // name -> {q, t[], r[], p[], y[], ok, canvas...}
  const zero = {};                                // name -> zero quaternion (display only)

  // ---------------- small helpers ----------------
  const qmul = (a, b) => [a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3], a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1], a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]];
  const qconj = (q) => [q[0], -q[1], -q[2], -q[3]];
  function rpy(q) {                               // ZYX: roll about x, pitch about y, yaw about z (deg)
    const [w, x, y, z] = q;
    return [Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)) * D,
      Math.asin(Math.max(-1, Math.min(1, 2 * (w * y - z * x)))) * D,
      Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)) * D];
  }
  function rot(q, v) {                            // rotate vector v by q
    const p = qmul(qmul(q, [0, v[0], v[1], v[2]]), qconj(q));
    return [p[1], p[2], p[3]];
  }
  const css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
  const load = (k, d) => { try { return JSON.parse(localStorage.getItem(k)) ?? d; } catch { return d; } };
  const save = (k, v) => { try { localStorage.setItem(k, JSON.stringify(v)); } catch { /* private mode */ } };
  const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  function toast(text, cls = "") {
    const t = document.createElement("div"); t.className = "toast " + cls; t.textContent = text;
    $("toasts").appendChild(t); setTimeout(() => t.remove(), 4500);
  }
  async function api(path, body) {
    const r = await fetch(path, body === undefined ? { cache: "no-store" } :
      { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
    const j = await r.json().catch(() => ({ ok: false, error: `HTTP ${r.status}` }));
    if (j.ok === false) throw new Error(j.error || "failed");
    return j;
  }
  const tryApi = (p, b) => api(p, b).catch((e) => { toast(e.message, "bad"); return null; });

  // ---------------- views ----------------
  const VIEWS = ["connect", "session", "participant", "cal", "record"];
  function showView() {
    let v = location.hash.slice(1);
    if (!VIEWS.includes(v)) v = S && S.link && S.link.connected ? "record" : "connect";
    for (const k of VIEWS) $("v-" + k).classList.toggle("hidden", k !== v);
    for (const a of document.querySelectorAll("#flow a[data-v]")) a.classList.toggle("cur", a.dataset.v === v);
    for (const f of document.querySelectorAll(`#v-${v} iframe[data-src]`)) if (!f.src) f.src = f.dataset.src;   // load on first view
    if (v === "connect") pollBoards();
    if (v === "record") { refreshTrial(); refreshRecordings(); sizeCanvases(); }
    document.body.dataset.view = v;
  }
  window.addEventListener("hashchange", showView);

  // ---------------- date / subject (shared by all steps) ----------------
  const today = () => { const d = new Date(); return new Date(d - d.getTimezoneOffset() * 60000).toISOString().slice(0, 10); };   // local date
  $("date").value = load("wl.date", today());
  $("subject").value = load("wl.subject", "sub01");
  $("task").value = load("wl.task", "flexion");
  const who = () => ({ date: $("date").value, subject: $("subject").value.trim() || "sub01" });
  function updateWho() {
    const w = who();
    $("who").textContent = `${w.date} · ${w.subject}`;
    $("recWho").textContent = `${w.date} · ${w.subject}`;
    save("wl.date", w.date); save("wl.subject", w.subject); save("wl.task", $("task").value);
    const d = w.date.replace(/-/g, "").slice(2);
    $("outPath").textContent = `data/${d}/${w.subject}/${w.subject}_${$("task").value || "task"}_trial${String($("trial").value).padStart(2, "0")}/`;
  }
  for (const id of ["date", "subject"]) $(id).addEventListener("change", () => { updateWho(); loadInfo(); refreshTrial(); refreshRecordings(); });
  $("task").addEventListener("change", () => { updateWho(); refreshTrial(); });
  $("trial").addEventListener("input", updateWho);

  // ---------------- session / participant ----------------
  const SESS = { start: "s_start", location: "s_location", protocol: "s_protocol", irb: "s_irb", team: "s_team", notes: "s_notes" };
  const PART = { age: "p_age", sex: "p_sex", height_cm: "p_height", weight_kg: "p_weight", dominant: "p_side", group: "p_group",
    pain_0_10: "p_pain", history: "p_history" };
  function fill(map, data) {
    for (const [k, id] of Object.entries(map)) $(id).value = data && data[k] != null ? data[k] : "";
  }
  function read(map) { return Object.fromEntries(Object.entries(map).map(([k, id]) => [k, $(id).value])); }
  function bmi() {
    const h = +$("p_height").value / 100, w = +$("p_weight").value;
    $("p_bmi").value = h > 0 && w > 0 ? (w / (h * h)).toFixed(1) : "";
  }
  $("p_height").addEventListener("input", bmi); $("p_weight").addEventListener("input", bmi);
  async function loadInfo() {
    const w = who();
    const j = await api(`/api/info?date=${encodeURIComponent(w.date)}&subject=${encodeURIComponent(w.subject)}`).catch(() => null);
    if (!j) return;
    const si = j.session_info || (j.last_session_info ? { ...j.last_session_info, start: "", notes: "" } : null);
    fill(SESS, si);
    fill(PART, j.participant);
    $("p_consent").checked = !!(j.participant && j.participant.consent);
    bmi();
    $("sessSaved").textContent = j.session_info ? "saved " + j.session_info.saved : j.last_session_info ? "pre-filled from the last session" : "not saved yet";
    $("partSaved").textContent = j.participant ? "saved " + j.participant.saved : "not saved yet";
    markFlow("session", !!j.session_info); markFlow("participant", !!j.participant);
  }
  $("saveSession").onclick = async () => {
    const w = who();
    if (await tryApi("/api/info", { ...w, kind: "session_info", data: { ...read(SESS), date: w.date, subject: w.subject } })) { toast("Session saved", "ok"); loadInfo(); }
  };
  $("saveParticipant").onclick = async () => {
    const w = who();
    const data = { ...read(PART), bmi: $("p_bmi").value, consent: $("p_consent").checked, subject: w.subject };
    if (await tryApi("/api/info", { ...w, kind: "participant", data })) {
      toast("Participant saved", "ok"); loadInfo();
      if (+data.height_cm >= 100) pushHeight(+data.height_cm);
    }
  };
  async function pushHeight(cm) {                // the spine model's height = the participant's
    const j = await api("/api/spine_cal").catch(() => null);
    const cal = (j && j.cal) || {};
    if (cal.height_cm === cm) return;
    await tryApi("/api/spine_cal", { ...cal, height_cm: cm });
  }
  window.FlowMark = (k, on) => markFlow(k, on);
  function markFlow(k, on) {
    const a = document.querySelector(`#flow a[data-v="${k}"]`); if (a) a.classList.toggle("done", !!on);
  }

  // ---------------- connect ----------------
  $("addr").value = load("wl.addr", "192.168.4.1");
  async function pollBoards() {
    const j = await api("/api/boards").catch(() => null);
    if (!j) return;
    const cur = S && S.link && S.link.connected ? S.link.addr : null;
    $("wifiList").innerHTML = j.wifi.length ? j.wifi.map((b) => {
      const a = `${b.ip}:${b.port}`;
      const bars = b.rssi ? Math.max(0, Math.min(4, Math.round((b.rssi + 95) / 10))) : 0;
      return `<div class="brow${a === cur ? " cur" : ""}"><span class="dot ${a === cur ? "on" : ""}"></span>
        <b>${esc(b.name)}</b><span class="mono">${esc(a)}</span>
        <span class="hint">${b.mode === "ap" ? "own network" : esc(b.ssid)}${b.rssi ? ` · ${b.rssi} dBm ${"▮".repeat(bars)}${"▯".repeat(4 - bars)}` : ""}${b.client && a !== cur ? " · in use" : ""}</span>
        <button class="btn small" data-addr="${esc(a)}">${a === cur ? "Reconnect" : "Connect"}</button></div>`;
    }).join("") : `<div class="empty">No bridge heard yet. Is the PC on the same WiFi (or the bridge's own IMU-WIFI-xxxx network)?</div>`;
    $("beaconHint").textContent = j.beacon_error ? j.beacon_error + " — enter the address below." :
      "Bridges announce themselves every second (UDP 3334). If none shows, allow Python in the Windows firewall or type the address.";
    for (const b of $("wifiList").querySelectorAll("button[data-addr]")) b.onclick = () => connect("wifi", b.dataset.addr);
    const sel = $("usbPort"), was = sel.value;
    sel.innerHTML = j.usb.length ? j.usb.map((p) => `<option value="${esc(p.port)}">${esc(p.port)} · ${esc(p.desc)}${p.teensy ? " (Teensy)" : ""}</option>`).join("")
      : `<option value="">no serial port</option>`;
    if (was && [...sel.options].some((o) => o.value === was)) sel.value = was;
  }
  setInterval(() => { if (document.body.dataset.view === "connect") pollBoards(); }, 2000);
  async function connect(kind, addr) {
    if (kind === "wifi") { $("addr").value = addr; save("wl.addr", addr); }
    if (await tryApi("/api/connect", { kind, addr })) toast(`Connecting to ${addr}…`);
  }
  $("connWifi").onclick = () => connect("wifi", $("addr").value.trim());
  $("addr").addEventListener("keydown", (e) => { if (e.key === "Enter") $("connWifi").click(); });
  $("connUsb").onclick = () => connect("usb", $("usbPort").value);
  $("disconnect").onclick = () => tryApi("/api/disconnect", {});
  $("cmdRestart").onclick = () => tryApi("/api/command", { cmd: "r" }).then((j) => j && toast("Restarting the IMUs (a few seconds)…"));
  $("cmdStatus").onclick = () => tryApi("/api/command", { cmd: "s" });
  $("optFill").onchange = () => tryApi("/api/settings", { auto_fill: $("optFill").checked });
  $("optAuto").onchange = () => tryApi("/api/settings", { auto_connect: $("optAuto").checked });

  function renderLink() {
    const l = S.link || {}, b = S.board || {}, br = S.bridge, inf = S.info || {};
    const rows = [
      ["link", l.connected ? `${l.kind === "wifi" ? "WiFi" : "USB"} ${l.addr}` : (l.want ? `retrying ${l.want[1]}` : "not connected")],
      ["", l.note && !l.connected ? l.note : ""],
      ["frames", `${S.rate_hz.toFixed(1)} Hz at the PC`],
      ["link quality", `${l.drops} drop(s) · ${l.bad_packets} bad packet(s) · ${(l.rx_bytes / 1e6).toFixed(1)} MB`],
    ];
    if (br) rows.push(["bridge", `${br.name} · ${br.mode === "ap" ? "own network" : br.mode === "sim" ? "simulator" : br.ssid} · ${br.ip}`],
      ["WiFi signal", br.mode === "sta" || br.mode === "sim" ? `${br.rssi} dBm (ch ${br.ch})` : `own network (ch ${br.ch})`],
      ["bridge errors", `${br.bad} bad from Teensy · ${br.drops} dropped to PC`]);
    if (inf.fw) rows.push(["firmware", `${inf.fw} ${inf.ver} · ${inf.npods} IMUs · ${Math.round(1e6 / (+inf.frame_us || 10000))} Hz`]);
    if (b.sd) rows.push(["SD card", b.sd === "ok" ? `OK · ${b.free_mb} MB free · ${b.file}` : b.sd === "off" ? "not built in" : "MISSING (only the PC copy is saved)"]);
    if (b.i2c_err) rows.push(["Teensy", `I2C errors ${b.i2c_err} · missed frames ${b.missed} · link drops ${b.link_drop} · up ${b.up_s} s`]);
    if (S.board_age_s > 3) rows.push(["", `no status from the Teensy for ${S.board_age_s} s`]);
    $("linkTable").innerHTML = rows.filter((r) => r[1]).map(([k, v]) => `<tr><td>${esc(k)}</td><td>${esc(v)}</td></tr>`).join("");
    $("linkNote").textContent = l.error && !l.connected ? l.error : "";
    $("linkNote").title = $("linkNote").textContent;
    $("optFill").checked = !!S.settings.auto_fill; $("optAuto").checked = !!S.settings.auto_connect;
    $("podTable").innerHTML = `<tr><th>IMU</th><th>where</th><th>addr</th><th>Hz</th><th>fresh</th><th></th></tr>` +
      (S.pods.length ? S.pods.map((p) => {
        const good = p.ok && (p.hz == null || p.hz > 0.9 * (S.expected_hz || 100));
        return `<tr><td><b>${esc(p.name)}</b></td><td>${esc(p.where ? "mux " + p.where[0] + " ch" + p.where.slice(1) : "")}</td><td>${p.addr ? "0x" + esc(p.addr) : ""}</td>
        <td>${p.hz != null ? p.hz.toFixed(1) : "—"}</td><td>${p.fresh_pct != null ? p.fresh_pct.toFixed(0) + " %" : "—"}</td>
        <td><span class="pill ${good ? "good" : p.ok ? "warn" : "bad"}">${good ? "OK" : p.ok ? "slow" : "NO DATA"}</span></td></tr>`;
      }).join("") : `<tr><td colspan="6" class="empty">No board.</td></tr>`);
  }

  // ---------------- log ----------------
  function addLog(items) {
    const el = $("log"), atEnd = el.scrollTop + el.clientHeight >= el.scrollHeight - 8;
    for (const it of items) {
      if (it.text.startsWith("@stat") || it.text.startsWith("# columns")) continue;
      const d = document.createElement("div");
      d.className = `ll ${it.level} ${it.src}`;
      d.textContent = `${new Date(it.t * 1000).toLocaleTimeString()}  ${it.text}`;
      el.appendChild(d);
      if (it.level === "warn" && it.src !== "board") toast(it.text, "warn");
    }
    while (el.children.length > 500) el.firstChild.remove();
    if (atEnd) el.scrollTop = el.scrollHeight;
  }
  $("logBoard").onchange = () => $("log").classList.toggle("noboard", !$("logBoard").checked);

  // ---------------- record ----------------
  let lastToggle = 0;
  async function refreshTrial() {
    if (S && S.rec) return;
    const w = who();
    const j = await api(`/api/next_trial?date=${encodeURIComponent(w.date)}&subject=${encodeURIComponent(w.subject)}&task=${encodeURIComponent($("task").value)}`).catch(() => null);
    if (j) { $("trial").value = j.trial; updateWho(); }
  }
  async function toggleRec() {
    const now = Date.now();
    if (now - lastToggle < 1000) return;          // a second press within 1 s is ignored
    lastToggle = now;
    $("recBtn").disabled = true;
    if (S && S.rec) {
      const j = await tryApi("/api/stop", {});
      if (j && j.summary) {
        const s = j.summary;
        toast(`Saved ${s.name}: ${s.frames} frames, ${s.missing} missing`, s.missing ? "warn" : "ok");
      }
      refreshTrial(); refreshRecordings();
    } else if (S && S.board && S.board.rec === "1") {
      await tryApi("/api/stop", {});
    } else {
      const w = who();
      const j = await tryApi("/api/start", { ...w, task: $("task").value.trim() || "task", trial: +$("trial").value, note: $("markText").value });
      if (j) toast(`Recording ${j.name}`, "ok");
    }
    $("recBtn").disabled = false;
  }
  $("recBtn").onclick = toggleRec;
  async function marker() {
    if (!S || !S.rec) return;
    const j = await tryApi("/api/marker", { text: $("markText").value });
    if (j) toast(`Marker ${j.n}`);
  }
  $("markBtn").onclick = marker;
  function renderRec() {
    const r = S.rec, b = $("recBtn");
    const stray = !r && S.board && S.board.rec === "1";
    b.disabled = !(S.link && S.link.connected) && !r;
    b.className = "btn big " + (r || stray ? "stop" : "start");
    b.innerHTML = r ? (S.state === "stopping" ? "Stopping…" : "Stop <kbd class='k'>Space</kbd>")
      : stray ? "Stop board recording" : S.state === "starting" ? "Starting…" : "Start <kbd class='k'>Space</kbd>";
    $("markBtn").disabled = !r;
    for (const id of ["task", "trial", "date", "subject"]) $(id).disabled = !!r;
    if (r) {
      $("stTime").textContent = r.elapsed.toFixed(1) + " s";
      $("stFrames").textContent = r.frames;
      $("stMissing").textContent = r.missing;
      $("stMissing").className = "sv mono" + (r.missing ? " warnc" : "");
      $("stMarkers").textContent = r.markers;
      $("outPath").textContent = "data/" + r.rel + "/";
    }
    const bd = S.board || {};
    $("stSd").textContent = bd.sd === "ok" ? `SD: ${r ? "recording " + (r.sd_file || bd.file) : "ready"} · ${bd.free_mb} MB free${+bd.ovr ? ` · ${bd.ovr} overruns` : ""}`
      : bd.sd ? "SD: no card — only the PC copy is saved" : "SD: —";
  }
  $("recAll").onchange = refreshRecordings;
  async function refreshRecordings() {
    const j = await api("/api/recordings").catch(() => null);
    if (!j) return;
    const w = who(), d = w.date.replace(/-/g, "").slice(2);
    const items = $("recAll").checked ? j.items : j.items.filter((r) => r.date === d && r.subject === w.subject);
    const dump = S && S.dump;
    $("recList").innerHTML = items.length ? items.slice(0, 60).map((r) => {
      const filled = r.filled ? (r.filled.still_missing ? `${r.filled.from_sd} filled, ${r.filled.still_missing} still missing` : `gaps filled from SD`) : "";
      const busy = dump && dump.rel === r.rel;
      const canFetch = r.sd_file && !r.has_sd;
      return `<div class="rrow"><div class="rn"><b>${esc(r.name)}</b>
          <span class="hint">${$("recAll").checked ? esc(r.date + " " + r.subject) + " · " : ""}${r.duration_s != null ? r.duration_s.toFixed(1) + " s" : ""} · ${r.frames} frames</span></div>
        <div class="rt">${r.missing ? `<span class="pill ${filled && !r.filled.still_missing ? "good" : "warn"}">${r.missing} missing${filled ? " · " + filled : ""}</span>` : `<span class="pill good">complete</span>`}
          ${r.sd_file ? `<span class="pill">${esc(r.sd_file)}${r.has_sd ? " ✓" : ""}</span>` : `<span class="pill">no SD</span>`}</div>
        <div class="ra">
          ${busy ? `<span class="hint">fetching ${Math.round(100 * dump.got / (dump.size || 1))} %</span>` : canFetch ? `<button class="btn small" data-fetch="${esc(r.rel)}" title="Download the SD copy over the link">Fetch SD</button>` : ""}
          <button class="btn small ghost" data-open="${esc(r.rel)}" title="Open the folder">Folder</button>
          <a class="btn small ghost" href="/review#${encodeURIComponent(r.rel)}">Review</a></div></div>`;
    }).join("") : `<div class="empty">No recordings for ${esc(w.date)} · ${esc(w.subject)} yet.</div>`;
    for (const x of $("recList").querySelectorAll("[data-fetch]")) x.onclick = () => tryApi("/api/fetch_sd", { rel: x.dataset.fetch }).then(() => setTimeout(refreshRecordings, 300));
    for (const x of $("recList").querySelectorAll("[data-open]")) x.onclick = () => tryApi("/api/open", { rel: x.dataset.open });
  }

  // ---------------- live IMU tiles: 3D board + roll / pitch / yaw ----------------
  function buildGrid() {
    const g = $("imuGrid");
    g.innerHTML = names.map((n) => `<div class="imu" id="imu-${n}"><div class="imuhead"><b>${esc(n)}</b><span class="mono angtxt" id="ang-${n}">—</span><span class="pill" id="st-${n}">—</span></div>
      <div class="imubody"><canvas class="board"></canvas><canvas class="plot"></canvas></div></div>`).join("") ||
      `<div class="empty">Connect a board to see its IMUs.</div>`;
    for (const n of names) {
      const el = $("imu-" + n);
      live[n] = { q: null, t: [], a: [], ok: 0, board: el.querySelector(".board"), plot: el.querySelector(".plot") };
    }
    sizeCanvases();
  }
  function sizeCanvases() {
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    for (const n of names) {
      const L = live[n]; if (!L) continue;
      for (const c of [L.board, L.plot]) {
        const w = c.clientWidth, h = c.clientHeight;
        if (w && h && (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr))) { c.width = Math.round(w * dpr); c.height = Math.round(h * dpr); }
      }
    }
  }
  window.addEventListener("resize", sizeCanvases);
  function zeroAll() { for (const n of names) if (live[n] && live[n].q) zero[n] = live[n].q.slice(); toast("Display zeroed (recorded data unchanged)"); }
  $("zeroBtn").onclick = zeroAll;
  const disp = (n, q) => (zero[n] ? qmul(qconj(zero[n]), q) : q);

  function onRows(rows) {
    for (const r of rows) {
      const t = r[0] / 1e6;
      for (let k = 0; k < names.length; k++) {
        const L = live[names[k]]; if (!L) continue;
        const o = 3 + 6 * k; if (r.length < o + 6) continue;
        L.ok = r[o];
        if (!r[o]) continue;
        L.q = [r[o + 2], r[o + 3], r[o + 4], r[o + 5]];
        L.t.push(t); L.a.push(rpy(disp(names[k], L.q)));
      }
    }
    for (const n of names) {
      const L = live[n]; if (!L || !L.t.length) continue;
      const cut = L.t[L.t.length - 1] - H;
      let i = 0; while (i < L.t.length && (L.t[i] < cut || L.t[i] > L.t[L.t.length - 1])) i++;
      if (i) { L.t.splice(0, i); L.a.splice(0, i); }
    }
  }

  const BOX = (() => {                           // board 3.0 x 2.0 x 0.4, corners and faces
    const X = 1.5, Y = 1.0, Z = 0.2, v = [];
    for (const x of [-X, X]) for (const y of [-Y, Y]) for (const z of [-Z, Z]) v.push([x, y, z]);
    const f = [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]];
    return { v, f, n: [[-1, 0, 0], [1, 0, 0], [0, -1, 0], [0, 1, 0], [0, 0, -1], [0, 0, 1]] };
  })();
  function project(p, s, cx, cy) {               // view from the front-left, a little above; world Z up
    const a = -0.6, e = 0.45;
    const x1 = p[0] * Math.cos(a) - p[1] * Math.sin(a), y1 = p[0] * Math.sin(a) + p[1] * Math.cos(a);
    return [cx + x1 * s, cy - (p[2] * Math.cos(e) - y1 * Math.sin(e)) * s, y1 * Math.cos(e) + p[2] * Math.sin(e)];
  }
  function drawBoard(c, q, ok) {
    const g = c.getContext("2d"), w = c.width, h = c.height;
    g.clearRect(0, 0, w, h);
    const s = Math.min(w, h) * 0.24, cx = w / 2, cy = h / 2;
    if (!q) { g.fillStyle = css("--text-3"); g.font = `${12 * (w / c.clientWidth || 1)}px system-ui`; g.textAlign = "center"; g.fillText(ok ? "…" : "no data", cx, cy); return; }
    const P = BOX.v.map((v) => project(rot(q, v), s, cx, cy));
    const faces = BOX.f.map((f, i) => ({ f, z: f.reduce((a, k) => a + P[k][2], 0) / 4, n: rot(q, BOX.n[i]), top: i === 5 }));
    faces.sort((a, b) => a.z - b.z);
    const base = css("--accent");
    for (const F of faces) {
      const light = Math.max(0.25, 0.55 + 0.45 * (F.n[2] * 0.8 + F.n[0] * 0.2));
      g.beginPath(); F.f.forEach((k, i) => (i ? g.lineTo(P[k][0], P[k][1]) : g.moveTo(P[k][0], P[k][1]))); g.closePath();
      g.globalAlpha = 0.25 + 0.6 * light; g.fillStyle = F.top ? base : css("--text-3"); g.fill();
      g.globalAlpha = 1; g.strokeStyle = css("--border-strong"); g.lineWidth = 1; g.stroke();
    }
    const o = project([0, 0, 0], s, cx, cy);
    [["--roll", [2.2, 0, 0]], ["--pitch", [0, 1.7, 0]], ["--yaw", [0, 0, 1.3]]].forEach(([col, v]) => {
      const p = project(rot(q, v), s, cx, cy);
      g.strokeStyle = css(col); g.lineWidth = 2 * (w / (c.clientWidth || w)); g.beginPath(); g.moveTo(o[0], o[1]); g.lineTo(p[0], p[1]); g.stroke();
    });
  }
  function drawPlot(c, L) {
    const g = c.getContext("2d"), w = c.width, h = c.height;
    g.clearRect(0, 0, w, h);
    const k = w / (c.clientWidth || w);
    g.strokeStyle = css("--border"); g.lineWidth = 1;
    g.beginPath(); g.moveTo(0, h / 2); g.lineTo(w, h / 2); g.stroke();
    if (L.t.length < 2) return;
    let m = 30; for (const a of L.a) for (const v of a) m = Math.max(m, Math.abs(v));
    m = Math.min(180, Math.ceil(m / 30) * 30);
    const t1 = L.t[L.t.length - 1], t0 = t1 - H, step = Math.max(1, Math.floor(L.t.length / w * 1.5));
    ["--roll", "--pitch", "--yaw"].forEach((col, j) => {
      g.strokeStyle = css(col); g.lineWidth = 1.5 * k; g.beginPath();
      let prev = null;
      for (let i = 0; i < L.t.length; i += step) {
        const x = (L.t[i] - t0) / H * w, y = h / 2 - L.a[i][j] / m * (h / 2 - 2);
        if (prev !== null && Math.abs(L.a[i][j] - prev) > 180) g.moveTo(x, y); else if (i) g.lineTo(x, y); else g.moveTo(x, y);
        prev = L.a[i][j];
      }
      g.stroke();
    });
    g.fillStyle = css("--text-3"); g.font = `${10 * k}px ui-monospace, Consolas, monospace`; g.textAlign = "left";
    g.fillText(`±${m}°`, 3 * k, 11 * k);
  }
  let frameNo = 0;
  function render() {
    frameNo++;
    if (document.body.dataset.view === "record" && frameNo % 2 === 0) {
      for (const n of names) {
        const L = live[n]; if (!L) continue;
        const q = L.q ? disp(n, L.q) : null;
        drawBoard(L.board, q, L.ok);
        drawPlot(L.plot, L);
        const a = L.a[L.a.length - 1];
        $("ang-" + n).textContent = a ? a.map((v) => (v >= 0 ? " " : "") + v.toFixed(0).padStart(4)).join(" ") : "—";
      }
    }
    requestAnimationFrame(render);
  }
  requestAnimationFrame(render);

  // ---------------- status ----------------
  function renderStatus() {
    const l = S.link || {};
    const conn = l.connected, rec = !!S.rec;
    const E = S.expected_hz || 100;                    // the board's frame rate (from @info)
    $("connDot").className = "dot " + (conn ? (S.rate_hz > 0.9 * E ? "on" : "wait") : l.want ? "wait" : "");
    $("connText").textContent = conn ? S.port : l.want ? `Reconnecting to ${l.want[1]}…` : "No board";
    const br = S.bridge;
    $("rssiChip").classList.toggle("hidden", !(conn && br && br.rssi && +br.rssi !== 0));
    if (br && +br.rssi) {
      const r = +br.rssi;
      $("rssiChip").textContent = `WiFi ${r} dBm`;
      $("rssiChip").className = "chip mono " + (r > -65 ? "good" : r > -78 ? "warn" : "bad");
    }
    $("rateChip").textContent = `${S.rate_hz.toFixed(0)} Hz`;
    $("rateChip").className = "chip mono " + (!conn ? "" : S.rate_hz > 0.9 * E ? "good" : S.rate_hz > 0.5 * E ? "warn" : "bad");
    const st = $("stateBadge");
    st.textContent = rec ? "REC" : (S.state || "—").toUpperCase();
    st.className = "badge " + (rec ? "rec" : S.state === "idle" ? "idle" : ["connecting", "starting", "stopping"].includes(S.state) ? "busy" : "");
    // banners
    const bn = [];
    if (S.stop_pending) bn.push(["warn", "Stop was pressed while the link was down: the board is told to stop as soon as it is back."]);
    if (!rec && S.board && S.board.rec === "1" && conn) bn.push(["warn", "The board is recording without this GUI (left from before).", "Stop board"]);
    if (rec && !conn) bn.push(["bad", "Link lost — the Teensy keeps recording to its SD card. Reconnecting…"]);
    if (conn && S.board && S.board.sd === "missing") bn.push(["warn", "No SD card in the Teensy: recordings exist only as the WiFi copy."]);
    const bad = S.pods.filter((p) => !p.ok).map((p) => p.name);
    if (conn && bad.length && S.pods.length) bn.push(["warn", `No data from ${bad.join(", ")}.`, "Restart IMUs"]);
    const html = bn.map(([c, t, b]) => `<div class="banner ${c}">${esc(t)}${b ? `<button class="btn small" data-b="${esc(b)}">${esc(b)}</button>` : ""}</div>`).join("");
    if ($("banners").dataset.h !== html) {
      $("banners").innerHTML = html; $("banners").dataset.h = html;
      for (const x of $("banners").querySelectorAll("[data-b]")) x.onclick = () => (x.dataset.b === "Stop board" ? tryApi("/api/stop", {}) : $("cmdRestart").click());
    }
    for (const n of names) {
      const p = S.pods.find((x) => x.name === n), el = $("st-" + n); if (!el || !p) continue;
      el.textContent = p.ok ? (p.hz != null ? p.hz.toFixed(0) + " Hz" : "OK") : "NO DATA";
      el.className = "pill " + (p.ok ? (p.hz == null || p.hz > 0.9 * (S.expected_hz || 100) ? "good" : "warn") : "bad");
    }
    renderLink();
    renderRec();
    if (window.connRender) window.connRender(S, { api, toast });
  }

  let lastDump = null, wasRec = false, lastListT = 0;
  function connectStream() {
    const es = openStream();
    es.onmessage = (ev) => {
      const m = JSON.parse(ev.data);
      if (m.s) {
        const first = !S;
        S = m.s;
        const pods = S.pods.map((p) => p.name);
        if (pods.join() !== names.join()) { names = pods; buildGrid(); }
        renderStatus();
        if (first) showView();
        const dj = JSON.stringify(S.last_dump);
        if (dj !== lastDump) { if (lastDump !== null) refreshRecordings(); lastDump = dj; }
        if (wasRec && !S.rec) { refreshTrial(); refreshRecordings(); }
        wasRec = !!S.rec;
        if (S.dump && document.body.dataset.view === "record" && Date.now() - lastListT > 1500) { lastListT = Date.now(); refreshRecordings(); }
      }
      if (m.f && m.f.length) onRows(m.f);
      if (m.log) addLog(m.log);
    };
    es.onerror = () => { $("connDot").className = "dot"; $("connText").textContent = "Server offline (start.bat)"; };
  }

  // ---------------- keys ----------------
  document.addEventListener("keydown", (e) => {
    const typing = /^(INPUT|TEXTAREA|SELECT)$/.test(document.activeElement.tagName);
    if (e.key === "Escape") { document.activeElement.blur(); $("keys").classList.add("hidden"); return; }
    if (typing || e.ctrlKey || e.altKey || e.metaKey) return;
    if (e.code === "Space") { e.preventDefault(); if (!e.repeat) toggleRec(); }
    else if (e.key === "m" || e.key === "M") marker();
    else if (e.key === "z" || e.key === "Z") zeroAll();
    else if (e.key === "?") $("keys").classList.toggle("hidden");
    else if (/^[1-5]$/.test(e.key)) location.hash = VIEWS[+e.key - 1];
  });
  $("helpBtn").onclick = () => $("keys").classList.toggle("hidden");
  $("keys").onclick = (e) => { if (e.target === $("keys")) $("keys").classList.add("hidden"); };

  updateWho();
  loadInfo();
  buildGrid();
  connectStream();
})();
