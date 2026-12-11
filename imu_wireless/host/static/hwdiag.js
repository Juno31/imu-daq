// Hardware diagnose over the Teensy's USB cable: the popup (2026-12-11). The server side is host/hwdiag.py; this file
// only shows its state (GET /api/hwdiag, four times a second while the popup is open) and sends the buttons
// (POST /api/hwdiag {action}). Five pages: prepare, connect the cable, the checks, wiggle test, result.
// Every check runs only when its button is pressed, and the popup changes page only when a button is pressed: the
// operator asked for this on 2026-12-11 ("don't move onto next automatically. wait for manual button click").
// The drawings are schematic (not to scale): the parts and cables are the ones of hardware/wiring.html.
(() => {
  "use strict";
  const $ = (id) => document.getElementById(id);
  const esc = (s) => String(s == null ? "" : s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  const dlg = $("hwDiag");
  if (!dlg) return;
  const PAGES = ["Prepare", "Connect USB", "Checks", "Wiggle test", "Result"];
  const WORD = { pass: "pass", warn: "check", fail: "fail", skip: "skipped", running: "running", pending: "not run" };
  const MARK = { pass: "✓", warn: "!", fail: "✕", skip: "–", running: "", pending: "" };
  let page = 0, D = null, timer = null, sig = "", busyBtn = false;

  async function api(body) {
    const r = await fetch("/api/hwdiag", body === undefined ? { cache: "no-store" } :
      { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
    const j = await r.json().catch(() => ({ ok: false, error: `HTTP ${r.status}` }));
    if (j.ok === false) throw new Error(j.error || "failed");
    return j;
  }
  const say = (text) => { $("hdMsg").textContent = text || ""; $("hdMsg").title = text || ""; };
  async function act(action, more) {
    if (busyBtn) return false;
    busyBtn = true;
    try { await api(Object.assign({ action }, more || {})); say(""); await poll(); return true; }
    catch (e) { say(e.message); return false; }
    finally { busyBtn = false; }
  }

  // ---------------- drawings ----------------
  // One drawing of the body module; `mode` adds what the page is about: "bench" (lying still), "usb" (the cable moved
  // from the power bank to the PC), "wiggle" (the numbered places to bend).
  function drawing(mode) {
    const imu = (x, y, n) => `<rect class="box" x="${x}" y="${y}" width="40" height="24" rx="4"/><text x="${x + 20}" y="${y + 16}" text-anchor="middle">${n}</text>`;
    const num = (x, y, n) => `<circle class="num" cx="${x}" cy="${y}" r="9"/><text class="numt" x="${x}" y="${y + 4}">${n}</text>`;
    let s = `<svg class="hd-svg" viewBox="0 0 440 300" role="img" aria-label="${mode === "usb" ? "The USB cable goes from the Teensy to the lab PC instead of the power bank" : mode === "wiggle" ? "Places to bend during the wiggle test" : "The body module and the six IMUs lying on the table"}">`;
    // Teensy + XIAO
    s += `<rect class="box teensy" x="150" y="118" width="150" height="46" rx="5"/><text class="t-b" x="225" y="138" text-anchor="middle">Teensy 4.1</text>`;
    s += `<text x="225" y="153" text-anchor="middle">SD card · XIAO bridge below</text>`;
    s += `<rect class="box" x="296" y="130" width="14" height="22" rx="2"/><text x="308" y="180" text-anchor="end">micro-USB</text>`;
    // leads and muxes
    s += `<path class="wire" d="M170 118 C170 96 150 92 132 84"/><path class="wire" d="M170 164 C170 186 150 190 132 198"/>`;
    s += `<rect class="box" x="76" y="66" width="56" height="30" rx="4"/><text class="t-b" x="104" y="85" text-anchor="middle">Mux A</text>`;
    s += `<rect class="box" x="76" y="186" width="56" height="30" rx="4"/><text class="t-b" x="104" y="205" text-anchor="middle">Mux B</text>`;
    s += `<text x="182" y="${mode === "wiggle" ? 92 : 100}">lead A</text><text x="182" y="${mode === "wiggle" ? 200 : 190}">lead B</text>`;
    const ys = [[18, 54, 90], [176, 212, 248]], names = [["T1", "T7", "T12"], ["L3", "L5", "S2"]];
    for (let k = 0; k < 2; k++) for (let i = 0; i < 3; i++) {
      const my = k ? 201 : 81;
      s += `<path class="wire" d="M76 ${my} C60 ${my} 62 ${ys[k][i] + 12} 50 ${ys[k][i] + 12}"/>` + imu(10, ys[k][i], names[k][i]);
    }
    if (mode === "bench") {
      s += `<line class="table" x1="4" y1="286" x2="436" y2="286"/><text x="220" y="280" text-anchor="middle">on the table, not worn, every cable plugged in as in a session</text>`;
      s += `<rect class="box" x="352" y="118" width="70" height="46" rx="6"/><text x="387" y="138" text-anchor="middle">power</text><text x="387" y="152" text-anchor="middle">bank</text>`;
      s += `<path class="wire" d="M310 141 L352 141"/>`;
    } else if (mode === "usb") {
      s += `<rect class="box" x="352" y="40" width="70" height="40" rx="6"/><text x="387" y="57" text-anchor="middle">power</text><text x="387" y="70" text-anchor="middle">bank</text>`;
      s += `<path class="gone" d="M310 136 C335 130 345 84 352 66"/>` + num(338, 96, 1);
      s += `<rect class="box" x="330" y="196" width="96" height="62" rx="6"/><rect class="box" x="338" y="204" width="80" height="38" rx="3"/>`;
      s += `<text class="t-b" x="378" y="227" text-anchor="middle">lab PC</text><text x="378" y="274" text-anchor="middle">this computer</text>`;
      s += `<path class="usb" d="M310 146 C345 152 368 170 370 196"/>` + num(352, 166, 2);
      s += `<line class="table" x1="4" y1="286" x2="320" y2="286"/>`;
    } else {
      s += `<rect class="box" x="330" y="196" width="96" height="62" rx="6"/><text class="t-b" x="378" y="231" text-anchor="middle">lab PC</text>`;
      s += `<path class="usb" d="M310 146 C345 152 368 170 370 196"/>`;
      s += num(153, 96, 1) + num(153, 186, 2);
      s += num(62, 42, 3) + num(60, 68, 3) + num(62, 98, 3) + num(62, 190, 4) + num(60, 222, 4) + num(62, 256, 4);
      s += num(322, 160, 5);
      s += `<line class="table" x1="4" y1="286" x2="320" y2="286"/>`;
    }
    return s + "</svg>";
  }

  // ---------------- rendering ----------------
  const stepOf = (id) => (D && D.steps.find((s) => s.id === id)) || { status: "pending", items: [], detail: "", advice: "", title: id };
  // run: a Run button in the row (page 3); its label is one of two words of the same width class, and the button has a
  // fixed width, so a finished check does not move anything
  function checkHtml(s, run) {
    const items = (s.items || []).map((i) => `<li class="${esc(i.status)}"><b>${esc(i.name)}</b> ${esc(i.text)}</li>`).join("");
    const live = D && (D.phase === "running" || D.phase === "wiggle"), usbOk = stepOf("usb").status === "pass" || stepOf("usb").status === "warn";
    const btn = run ? `<button class="btn small hd-run" data-step="${esc(s.id)}"${live || D.phase !== "ready" || (s.id !== "usb" && !usbOk) ? " disabled" : ""}>` +
      `${s.status === "pending" ? "Run" : "Run again"}</button>` : "";
    const isNext = run && D && D.next === s.id && D.phase === "ready";
    return `<li class="hd-check ${esc(s.status)}${isNext ? " next" : ""}"><span class="hd-st">${MARK[s.status] || ""}</span><span class="hd-title">${esc(s.title)}</span>` +
      `<span class="hd-word">${WORD[s.status] || ""}</span>${btn}<div class="hd-more">${esc(s.detail)}` +
      (items ? `<ul class="hd-items">${items}</ul>` : "") + (s.advice ? `<p class="hd-adv">${esc(s.advice)}</p>` : "") + `</div></li>`;
  }
  function show(p) {
    page = p;
    document.querySelectorAll("#hwDiag .hd-page").forEach((el, i) => el.classList.toggle("on", i === p));
    document.querySelectorAll("#hdSteps li").forEach((el, i) => { el.classList.toggle("cur", i === p); el.classList.toggle("was", i < p); });
    render();
  }
  function render() {
    if (!D) return;
    const ph = D.phase, live = ph === "running" || ph === "ready" || ph === "wiggle";
    // page 2: the port
    const ports = D.ports || [], sel = $("hdPort"), cur = sel.value;
    const psig = ports.map((p) => p.port).join("|");
    if (sel.dataset.sig !== psig) {
      sel.dataset.sig = psig;
      sel.innerHTML = ports.length ? ports.map((p) => `<option value="${esc(p.port)}">${esc(p.port === "sim" ? "Simulator" : p.port)} · ${esc(p.desc)}</option>`).join("")
        : `<option value="">no Teensy on USB yet</option>`;
      if (ports.some((p) => p.port === cur)) sel.value = cur;
    }
    $("hdPortDot").className = "hd-dot " + (ports.length ? "ok" : "");
    $("hdPortText").textContent = D.busy ? `Cannot start: ${D.busy}.` : ports.length
      ? "Teensy found. Press Run the checks." : "Waiting for the Teensy to show up on USB (Windows needs a few seconds after plugging in).";
    // page 3: automatic checks
    const auto = D.steps.filter((s) => s.id !== "wiggle");
    const h = auto.map((st) => checkHtml(st, true)).join("");
    if ($("hdChecks").dataset.h !== h) { $("hdChecks").dataset.h = h; $("hdChecks").innerHTML = h; }
    // page 4: wiggle
    const w = D.wiggle || {}, on = ph === "wiggle";
    $("hdCount").textContent = on ? String(w.left_s) : String(w.total_s || 30);
    $("hdBar").style.width = on ? `${100 * (1 - w.left_s / (w.total_s || 30))}%` : (w.runs ? "100%" : "0");
    $("hdWiggleBtn").innerHTML = on ? '<i class="ic ic-stop" aria-hidden="true"></i>Stop' : (w.runs ? '<i class="ic ic-refresh" aria-hidden="true"></i>Run again' : '<i class="ic ic-play" aria-hidden="true"></i>Start 30 s');
    $("hdWiggleBtn").disabled = !(on || ph === "ready");
    const ws = stepOf("wiggle");
    $("hdWiggleState").textContent = on ? "Bend the cables now. Every loss appears below the moment it happens." :
      !w.runs ? "Not run yet." : ws.status === "pass" ? "No fault seen." : ws.detail;
    const ev = (D.events || []).map((e) => `<li class="${esc(e.level)}"><time>${w.runs > 1 ? esc(e.run) + "·" : ""}${Number(e.t).toFixed(1)} s</time>` +
      `<span>${esc(e.text)}${e.part ? ` → <b>${esc(e.part)}</b>` : ""}</span></li>`).join("") ||
      `<li class="hd-empty">${w.runs ? "No loss, no I2C error and no restart." : "Events of the wiggle test show here."}</li>`;
    if ($("hdEvents").dataset.h !== ev) { $("hdEvents").dataset.h = ev; $("hdEvents").innerHTML = ev; $("hdEvents").scrollTop = $("hdEvents").scrollHeight; }
    // page 5: result
    const v = D.verdict, bad = D.steps.filter((s) => s.status === "fail" || s.status === "warn");
    $("hdVerdict").className = "hd-verdict " + (v || "");
    $("hdVerdict").innerHTML = ph === "cancelled" ? "Cancelled <small>nothing was changed on the board</small>"
      : ph === "error" ? `Stopped by an error <small>${esc(D.error)}</small>`
      : v === "pass" ? "No hardware fault found <small>every check passed (skipped checks are listed below)</small>"
      : v === "warn" ? `Look at ${bad.length} point${bad.length === 1 ? "" : "s"} <small>no check failed, but not everything is clean</small>`
      : v === "fail" ? `${bad.filter((s) => s.status === "fail").length === 1 ? "1 check" : bad.filter((s) => s.status === "fail").length + " checks"} failed <small>the parts to look at are named below</small>`
      : "Not finished yet";
    const rh = D.steps.slice().sort((a, b) => ["fail", "warn", "pass", "skip", "pending", "running"].indexOf(a.status) - ["fail", "warn", "pass", "skip", "pending", "running"].indexOf(b.status)).map((st) => checkHtml(st, false)).join("");
    if ($("hdResult").dataset.h !== rh) { $("hdResult").dataset.h = rh; $("hdResult").innerHTML = rh; }
    $("hdReport").textContent = D.report ? `Saved as ${D.report} in the data folder. The IMUs were restarted: run the spine calibration (step 3) again before recording.` : "";
    const prev = D.prev;
    $("hdRestore").classList.toggle("hidden", !prev);
    $("hdRestore").disabled = !!D.restored || live;
    $("hdRestore").textContent = D.restored ? `Reconnecting over ${prev && prev.kind === "dongle" ? "the dongle" : "WiFi"}…` : `Reconnect over ${prev && prev.kind === "dongle" ? "the dongle" : "WiFi"}`;
    // footer buttons: one row, the same buttons on every page (disabled instead of hidden: nothing moves)
    const back = $("hdBack"), next = $("hdNext");
    back.disabled = page === 0 || page >= 2;
    let label = "Next", dis = false;
    const nextAuto = D.next && D.next !== "wiggle";
    if (page === 1) { label = "Open the port"; dis = !ports.length || !!D.busy || live; }
    else if (page === 2) {                               // one check per press; then the wiggle test page, on a press too
      label = ph === "running" || (ph === "ready" && nextAuto) ? "Run next check" : "Next: wiggle test"; dis = ph === "running";
      if (ph === "done" || ph === "error" || ph === "cancelled") label = "Result";
    }
    else if (page === 3) { label = "Finish"; dis = ph === "wiggle"; }
    else if (page === 4) { label = "Close"; }
    next.textContent = label; next.disabled = dis;
    $("hdClose").title = live ? "Cancel the run and close" : "Close (Esc)";
  }

  async function poll() {
    try {
      D = await api();
      render();                                          // never a page change here: only a button press changes the page
      sig = D.phase;
    } catch (e) { say(`No answer from the server: ${e.message}`); }
  }

  async function open() {
    say("");
    if (!dlg.open) dlg.showModal();
    await poll();
    const ph = D ? D.phase : "idle";
    show(ph === "running" || ph === "ready" ? 2 : ph === "wiggle" ? 3 : ph === "idle" ? 0 : 4);
    clearInterval(timer);
    timer = setInterval(poll, 250);
  }
  async function close() {
    clearInterval(timer); timer = null;
    const ph = D ? D.phase : "idle";
    try {
      if (ph === "running" || ph === "ready" || ph === "wiggle") await api({ action: "cancel" });
      else if (ph !== "idle") await api({ action: "reset" });
    } catch (e) { /* the server went away: nothing to cancel */ }
    if (dlg.open) dlg.close();
  }

  // ---------------- markup of the pages ----------------
  $("hdSteps").innerHTML = PAGES.map((t, i) => `<li><b>${i + 1}</b><span>${t}</span></li>`).join("");
  $("hdFigBench").innerHTML = drawing("bench");
  $("hdFigUsb").innerHTML = drawing("usb");
  $("hdFigWiggle").innerHTML = drawing("wiggle");

  $("btnHwDiag").onclick = open;
  $("hdClose").onclick = close;
  dlg.addEventListener("cancel", (e) => { e.preventDefault(); close(); });      // Esc
  $("hdBack").onclick = () => { if (page === 1) show(0); };
  $("hdNext").onclick = async () => {
    if (page === 0) show(1);
    else if (page === 1) { if (await act("start", { port: $("hdPort").value })) show(2); }
    else if (page === 2) {
      const ph = D && D.phase;
      if (ph === "ready" && D.next && D.next !== "wiggle") await act("run", { step: D.next });
      else show(ph === "ready" || ph === "wiggle" ? 3 : 4);
    }
    else if (page === 3) { if (D && D.phase === "ready") await act("finish"); show(4); }
    else close();
  };
  $("hdChecks").addEventListener("click", (e) => {   // a check's own Run / Run again button
    const b = e.target.closest(".hd-run");
    if (b && !b.disabled) act("run", { step: b.dataset.step });
  });
  $("hdWiggleBtn").onclick = () => act(D && D.phase === "wiggle" ? "stop_wiggle" : "wiggle");
  $("hdRestore").onclick = () => act("restore");
  window.HwDiag = { open, close };
})();
