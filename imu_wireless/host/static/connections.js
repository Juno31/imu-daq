// Step 1 · Connection check: live pin-out of the wireless IMU set (hardware/wiring.html).
// Every wire and part is drawn and coloured by what the live data say about it:
//   PC ~ WiFi ~ XIAO ESP32-S3 bridge; Teensy VIN -> XIAO 5V, GND -> GND, pin 8 (TX2) -> D7 (RX), D6 (TX) -> pin 7 (RX2);
//   Wire (19/18) -> Mux B, Wire1 (17/16) -> Mux A, mux ch0-2 -> IMUs (A: T1 T7 T12, B: L3 L5 S2); microSD; power bank.
// Evidence (server status): frames per second, bridge status packets (rx / bad counters, RSSI), the Teensy's @stat
// (I2C error counters, link_bad, SD) and @pod scan results, and the ping (p -> @pong) for the XIAO -> Teensy wire.
// Delsys Trigno EMG (Settings → Delsys EMG on, or connected): PC ~ Trigno Control Utility ~ base station ~ each paired
// sensor, from the server's EMG status (connected, base, SENSOR n PAIRED? / ACTIVE? re-read every 3 s between trials).
// An IMU can be left out of the setup (click it, Exclude; server setting "excluded_imus"): it is drawn dimmed, is not
// counted or listed as a problem, and is not shown, checked or recorded anywhere else until it is included again.
// app.js calls window.connRender(S, helpers) on every status tick.
(function () {
  const NS = "http://www.w3.org/2000/svg";
  const $ = (id) => document.getElementById(id);
  // Teensy 4.1 seen from the top, USB up: pin rows as printed on the board
  const LEFT = ["GND", "0", "1", "2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "12", "3V3",
    "24", "25", "26", "27", "28", "29", "30", "31", "32"];
  const RIGHT = ["VIN", "GND", "3V3", "23", "22", "21", "20", "19", "18", "17", "16", "15", "14", "13", "GND",
    "41", "40", "39", "38", "37", "36", "35", "34", "33"];
  const PY0 = 150, PITCH = 21, LX = 566, RX = 654, TB = [550, 670];
  const py = (i) => PY0 + i * PITCH;
  const USED = {                                    // side+index -> [signal colour, link key]
    L0: ["gnd", "xgnd"], L8: ["rx", "rx"], L9: ["tx", "tx"], L14: ["v33", "busA"],
    R0: ["v5", "x5v"], R1: ["gnd", "busB"], R2: ["v33", "busB"], R7: ["scl", "busB"], R8: ["sda", "busB"],
    R9: ["sda", "busA"], R10: ["scl", "busA"], R14: ["gnd", "busA"],
  };
  const LAY = { A: ["T1", "T7", "T12"], B: ["L3", "L5", "S2"] };
  const ORDER = [...LAY.A, ...LAY.B];
  const CH_Y = { B: [250, 290, 330, 370], A: [470, 510, 550, 590] };
  const MUX = { B: { y0: 220, y1: 400, bus: "Wire · 19 / 18", term: [["GND", 236, "gnd"], ["3V3", 256, "v33"], ["SCL", 297, "scl"], ["SDA", 318, "sda"]] },
    A: { y0: 440, y1: 620, bus: "Wire1 · 17 / 16", term: [["SDA", 470, "sda"], ["SCL", 490, "scl"], ["GND", 510, "gnd"], ["3V3", 530, "v33"]] } };
  const MX = [760, 880], IX = [960, 1228];
  const XB = [250, 440, 108, 372];                 // XIAO box x0 x1 y0 y1
  const W = 1250, H = 730;
  const ST = {};
  let svg = null, sel = null, lastProbs = "", autoScan = false, H_ = null, S = null, emgSig = null;
  const EB = [30, 230, 420, 470];                  // Trigno base box x0 x1 y0 y1; its sensors below it
  const emgOn = () => !!(S && S.emg && (S.emg.cfg.enabled || S.emg.connected || S.emg.busy));
  // Settings > IMU recording > Record IMU off: the whole IMU chain (link, bridge, Teensy, buses, IMUs, SD) is drawn
  // dimmed like an excluded IMU, is not counted and raises no problem; the EMG chain is checked as usual.
  const imuOff = () => !!(S && S.settings && S.settings.record_imu === false);
  const emgPaired = () => ((S && S.emg && S.emg.sensors) || []).filter((x) => x.paired);

  // ---------------- drawing ----------------
  function el(tag, attrs, parent, text) {
    const e = document.createElementNS(NS, tag);
    for (const [k, v] of Object.entries(attrs || {})) e.setAttribute(k, v);
    if (text != null) e.textContent = text;
    if (parent) parent.appendChild(e);
    return e;
  }
  const P = (pts) => "M" + pts.map((p) => p.join(",")).join("L");
  function link(key, sig, pts, opt = {}) {
    const g = el("g", { class: "cx-lk", "data-k": key }, svg.querySelector("#cxWires"));
    el("path", { d: P(pts), class: "cx-halo" }, g);
    el("path", { d: P(pts), class: `cx-w w-${sig}${opt.cable ? " cable" : ""}${opt.dash ? " dash" : ""}` }, g);
    return g;
  }
  function part(key, x, y, w, h, cls) {
    const g = el("g", { class: "cx-part " + (cls || ""), "data-k": key }, svg.querySelector("#cxParts"));
    el("rect", { x, y, width: w, height: h, rx: 7, class: "cx-box" }, g);
    return g;
  }
  const txt = (p, x, y, s, cls, a) => el("text", { x, y, class: cls || "", "text-anchor": a || "start" }, p, s);
  const badge = (g, x, y, a) => txt(g, x, y, "—", "cx-badge", a || "end");

  function build() {
    const host = $("connMap");
    host.innerHTML = "";
    svg = el("svg", { viewBox: `0 0 ${W} ${H}`, class: "cx-svg", role: "img", "aria-label": "Live wiring of the wireless IMU set" }, host);
    el("g", { id: "cxWires" }, svg); el("g", { id: "cxParts" }, svg); el("g", { id: "cxPins" }, svg);
    const pins = svg.querySelector("#cxPins"), wires = svg.querySelector("#cxWires");

    // PC and WiFi
    const pc = part("pc", 210, 12, 240, 40, "pc");
    txt(pc, 330, 37, "PC · this GUI", "cx-t", "middle");
    link("wifi", "wifi", [[330, XB[2]], [330, 52]], { dash: true });
    txt(wires, 338, 84, "WiFi · TCP 3333", "cx-s");
    // XIAO bridge
    const xb = part("xiao", XB[0], XB[2], XB[1] - XB[0], XB[3] - XB[2], "board");
    txt(xb, 300, 200, "XIAO ESP32-S3", "cx-t", "middle");
    txt(xb, 300, 215, "WiFi bridge · UART1", "cx-s", "middle");
    badge(xb, 300, 236, "middle");
    el("rect", { x: XB[0] - 12, y: 230, width: 16, height: 40, rx: 3, class: "cx-usb" }, xb);
    txt(xb, XB[0] + 10, 290, "USB-C (upload only)", "cx-s");
    for (const [y, name, sig] of [[128, "5V", "v5"], [150, "GND", "gnd"], [318, "D6 · TX", "rx"], [339, "D7 · RX", "tx"]]) {
      el("rect", { x: XB[1] - 5, y: y - 5, width: 10, height: 10, rx: 2, class: `cx-term w-${sig}` }, pins);
      txt(xb, XB[1] - 12, y + 3.5, name, "cx-pl b", "end");
    }
    // power bank -> Teensy USB
    const pb = part("pbank", 560, 58, 100, 26, "");
    txt(pb, 610, 75, "power bank", "cx-s", "middle");
    link("usb", "usb", [[610, 98], [610, 84]], { cable: true });
    // Teensy
    const tn = part("teensy", TB[0], 112, TB[1] - TB[0], 548, "board");
    el("rect", { x: 592, y: 98, width: 36, height: 18, rx: 3, class: "cx-usb" }, tn);
    txt(tn, 610, 138, "Teensy 4.1", "cx-t", "middle");
    for (const [side, names, x] of [["L", LEFT, LX], ["R", RIGHT, RX]]) {
      names.forEach((n, i) => {
        const u = USED[side + i];
        el("circle", { cx: x, cy: py(i), r: 5, class: u ? `cx-pin used w-${u[0]}` : "cx-pin" }, pins);
        txt(pins, side === "L" ? x + 10 : x - 10, py(i) + 3.5, n, "cx-pl" + (u ? " b" : ""), side === "L" ? "start" : "end");
      });
    }
    const sd = part("sd", 575, 646, 70, 30, "");
    txt(sd, 610, 665, "microSD", "cx-s", "middle");
    // Teensy <-> XIAO
    link("x5v", "v5", [[RX, py(0)], [684, py(0)], [684, 40], [470, 40], [470, 128], [XB[1], 128]]);
    txt(wires, 690, 60, "VIN → 5V", "cx-s");
    link("xgnd", "gnd", [[LX, py(0)], [XB[1], 150]]);
    link("rx", "rx", [[XB[1], 318], [LX, py(8)]]);
    link("tx", "tx", [[LX, py(9)], [XB[1], 339]]);
    txt(wires, 452, 311, "D6 → pin 7 (RX2)", "cx-s");
    txt(wires, 452, 354, "pin 8 (TX2) → D7 · 1 Mbaud", "cx-s");
    // buses -> muxes
    link("busB", "gnd", [[RX, py(1)], [720, py(1)], [720, 236], [MX[0], 236]]);
    link("busB", "v33", [[RX, py(2)], [700, py(2)], [700, 256], [MX[0], 256]]);
    link("busB", "scl", [[RX, py(7)], [MX[0], 297]]);
    link("busB", "sda", [[RX, py(8)], [MX[0], 318]]);
    link("busA", "sda", [[RX, py(9)], [730, py(9)], [730, 470], [MX[0], 470]]);
    link("busA", "scl", [[RX, py(10)], [710, py(10)], [710, 490], [MX[0], 490]]);
    link("busA", "gnd", [[RX, py(14)], [690, py(14)], [690, 510], [MX[0], 510]]);
    link("busA", "v33", [[LX, py(14)], [540, py(14)], [540, 700], [745, 700], [745, 530], [MX[0], 530]]);
    txt(wires, 548, 716, "3V3 (left row) → Mux A", "cx-s");
    for (const b of ["B", "A"]) {
      const m = MUX[b];
      const g = part("mux" + b, MX[0], m.y0, MX[1] - MX[0], m.y1 - m.y0, "");
      txt(g, 820, m.y0 + (b === "B" ? 132 : 108), `Mux ${b}`, "cx-t", "middle");
      txt(g, 820, m.y0 + (b === "B" ? 146 : 122), m.bus, "cx-s", "middle");
      txt(g, 820, m.y0 + (b === "B" ? 158 : 134), "PCA9546A · 0x70", "cx-s", "middle");
      badge(g, 820, m.y0 + (b === "B" ? 172 : 150), "middle");
      for (const [n, y, sig] of m.term) {
        el("rect", { x: MX[0] - 5, y: y - 5, width: 10, height: 10, rx: 2, class: `cx-term w-${sig}` }, pins);
        txt(g, MX[0] + 9, y + 3.5, n, "cx-pl", "start");
      }
      CH_Y[b].forEach((y, ch) => {
        el("rect", { x: MX[1] - 8, y: y - 6, width: 12, height: 12, rx: 2, class: "cx-sock" }, pins);
        txt(g, MX[1] - 12, y + 3.5, `ch${ch}`, "cx-pl", "end");
        const name = LAY[b][ch];
        if (!name) { txt(wires, MX[1] + 14, y + 3.5, "free", "cx-s"); return; }
        link("q_" + name, "qwiic", [[MX[1], y], [IX[0], y]], { cable: true });
        const j = ORDER.indexOf(name);
        const ig = part("imu_" + name, IX[0], y - 16, IX[1] - IX[0], 32, "");
        txt(ig, IX[0] + 12, y + 4.5, `IMU${j + 1} · ${name}`, "cx-t");
        el("text", { x: IX[0] + 120, y: y + 4, class: "cx-pl", "data-addr": name }, ig, "0x4A");
        badge(ig, IX[1] - 10, y + 4.5);
      });
    }
    el("g", { id: "cxEmg" }, svg);
    svg.addEventListener("click", (e) => { const g = e.target.closest("[data-k]"); select(g ? g.dataset.k : null); });
  }
  // Delsys part of the map: drawn again when the paired sensors change
  function buildEmg() {
    const on = emgOn(), list = emgPaired();
    const sig = on ? JSON.stringify(list.map((x) => [x.slot, emgName(x.slot)])) : "";
    if (sig === emgSig) return;
    emgSig = sig;
    const g = svg.querySelector("#cxEmg");
    g.innerHTML = "";
    if (!on) return;
    const wires = el("g", {}, g), parts = el("g", {}, g);
    const lk = el("g", { class: "cx-lk", "data-k": "emgsdk" }, wires);
    const pts = [[210, 32], [120, 32], [120, EB[2]]];
    el("path", { d: P(pts), class: "cx-halo" }, lk);
    el("path", { d: P(pts), class: "cx-w w-usb cable" }, lk);
    el("text", { x: 128, y: 400, class: "cx-s" }, wires, "USB · Trigno Control Utility");
    const b = el("g", { class: "cx-part board", "data-k": "emgbase" }, parts);
    el("rect", { x: EB[0], y: EB[2], width: EB[1] - EB[0], height: EB[3] - EB[2], rx: 7, class: "cx-box" }, b);
    txt(b, 130, EB[2] + 20, "Delsys Trigno base", "cx-t", "middle");
    badge(b, 130, EB[2] + 38, "middle");
    if (!list.length) { txt(g, 130, EB[3] + 26, "no sensor paired", "cx-s", "middle"); return; }
    const two = list.length > 7, wBox = two ? 88 : 180, step = list.length > 14 ? 24 : 28, xs = EB[0] + 20;
    list.forEach((x, i) => {
      const col = two ? i % 2 : 0, row = two ? Math.floor(i / 2) : i;
      const x0 = xs + col * (wBox + 8), y0 = EB[3] + 18 + row * step, yc = y0 + (step - 6) / 2;
      const rl = el("g", { class: "cx-lk", "data-k": "emg_" + x.slot }, wires);
      const rp = col ? [[x0, yc], [x0 - 8, yc]] : [[EB[0] + 8, EB[3]], [EB[0] + 8, yc], [x0, yc]];
      el("path", { d: P(rp), class: "cx-halo" }, rl);
      el("path", { d: P(rp), class: "cx-w w-wifi dash" }, rl);
      const sg = el("g", { class: "cx-part", "data-k": "emg_" + x.slot }, parts);
      el("rect", { x: x0, y: y0, width: wBox, height: step - 6, rx: 6, class: "cx-box" }, sg);
      txt(sg, x0 + 8, y0 + (step - 6) / 2 + 4, `${x.slot} · ${emgName(x.slot)}`, two ? "cx-pl b" : "cx-t");
      badge(sg, x0 + wBox - 7, y0 + (step - 6) / 2 + 4);
    });
  }
  const emgName = (slot) => ((S && S.emg && S.emg.cfg.names) || {})[String(slot)] || `S${slot}`;
  function emgAct(k, label) { if (ST[k]) ST[k].acts = [["emgconnect", "", label]]; }

  // ---------------- evidence -> states ----------------
  function set(k, s, badgeTxt, title, facts, fix) { ST[k] = { s, badge: badgeTxt, title, facts: facts || [], fix: fix || "" }; }
  // reset buttons for a problem: [what, target, label] (only those the firmware has wires for)
  function acts(k, list) { if (ST[k]) ST[k].acts = list.filter(Boolean); }
  const f1 = (v) => (v == null ? "—" : (+v).toFixed(1));

  function compute() {
    for (const k of Object.keys(ST)) delete ST[k];
    const s = S || {}, l = s.link || {}, C = s.conn || {}, R = C.rates || {}, br = s.bridge, bd = s.board || {};
    // wifi = the link goes through the bridge (WiFi, or the USB dongle's ESP-NOW radio)
    const dongle = l.kind === "dongle", dg = dongle ? s.dongle : null, radioUp = !!(dg && dg.link === "1");
    const conn = !!l.connected, wifi = l.kind === "wifi" || dongle, hz = s.rate_hz || 0, E = s.expected_hz || 100;   // E: board frame rate
    const brOk = wifi && conn && br && s.bridge_age_s != null && s.bridge_age_s < 3.5;
    const teensy = hz > 1 || (s.board_age_s != null && s.board_age_s < 3.5);
    set("pc", "ok", "", "PC · this GUI", [`IMU Wireless ${s.app_version || ""}`, `data folder ${s.data_dir || ""}`]);

    // WiFi link
    const wf = [];
    if (l.addr) wf.push(`address ${l.addr}`);
    if (br) wf.push(`bridge ${br.name} · ${br.mode === "ap" ? "own network" : br.mode === "sim" ? "simulator" : "network " + br.ssid} · ch ${br.ch}`);
    if (br && +br.rssi) wf.push(`signal ${br.rssi} dBm at the bridge`);
    wf.push(`${l.drops || 0} link drop(s) since start · ${l.bad_packets || 0} bad packet(s) at the PC`);
    if (l.error && !conn) wf.push("last error: " + l.error);
    if (dongle && conn) {                       // USB dongle: the radio link (ESP-NOW) takes the place of the WiFi link
      const df = [`dongle ${dg ? `${dg.name} ${dg.ver}` : "?"} on ${l.addr}`];
      if (dg) df.push(radioUp ? `linked to ${dg.peer} · channel ${dg.ch} · rate code ${dg.rate}` : `no bridge linked · looking on channel ${dg.ch}${dg.pair !== "any" ? " for " + dg.pair : ""}`);
      if (radioUp) df.push(`signal ${dg.rssi} dBm at the dongle${br && +br.now_rssi ? `, ${br.now_rssi} dBm at the bridge` : ""}`,
        `frame packets lost on the radio: ${dg.lost} of ${(+dg.rx_s || 0) + (+dg.lost || 0)}` + (R.radio_loss_pct != null ? ` (${R.radio_loss_pct} % in the last ${R.span_s} s)` : ""),
        `repeats: ${dg.retx} by the dongle, ${(br && br.now_retx) ?? "?"} by the bridge · ${dg.usb_drop} dropped at the USB port`);
      if (!dg) set("wifi", "warn", "NO STATUS", "Radio link · USB dongle", df, "The COM port is open but the dongle sends no status: is this the dongle's port, and does it run esp32_espnow_dongle?");
      else if (!radioUp) set("wifi", "bad", "NO RADIO", "Radio link · USB dongle", df,
        "The dongle hears no bridge it may use. Is the body module powered (the XIAO's LED blinks while it waits) and running esp32_wifi_bridge 1.2 or newer? If the dongle is paired to another bridge, press Any bridge or Pair on the left.");
      else if (+dg.rssi && +dg.rssi <= -80) set("wifi", "warn", `${dg.rssi} dBm`, "Radio link · USB dongle", df, "The signal is weak: frames may be lost (the SD card still has them). Move the dongle closer or onto a USB extension cable, and use the XIAO antennas.");
      else if ((R.radio_loss_pct || 0) > 2) set("wifi", "warn", `${R.radio_loss_pct} % LOST`, "Radio link · USB dongle", df, "Frame packets are lost on the radio (the SD card still has every frame). Busy 2.4 GHz air, distance, or the body between the antennas. Try the link test, another radio rate, or another AP_CHANNEL in the bridge.");
      else set("wifi", "ok", +dg.rssi ? `${dg.rssi} dBm` : "OK", "Radio link · USB dongle", df);
    } else if (conn && !wifi) set("wifi", "unk", "USB", "WiFi link", ["connected over the USB cable instead"], "The WiFi parts are not checked while the GUI uses USB. Connect over WiFi to check them.");
    else if (!conn && l.want) set("wifi", "bad", "NO LINK", "WiFi link", wf,
      `The PC cannot reach the bridge at ${l.want[1]}. Is the XIAO powered (its LED blinks while it waits)? Is the PC on the same network, or on the bridge's own IMU-WIFI-xxxx network? Is the address right (see the list on the left)?`);
    else if (!conn) set("wifi", "unk", "—", "WiFi link", ["not connected"], "Pick a bridge on the left, or type its address.");
    else {
      const r = br ? +br.rssi : 0, weak = br && br.mode === "sta" && r && r <= -75;
      if (weak) set("wifi", "warn", `${r} dBm`, "WiFi link", wf, "The signal at the bridge is weak: frames may be lost (the SD card still has them). Bring the router or PC closer, use the XIAO's external antenna, or use the bridge's own network.");
      else if ((l.drops || 0) > 0 && hz < 0.9 * E) set("wifi", "warn", "DROPS", "WiFi link", wf, "The link dropped and frames come slowly: check the signal and the distance.");
      else set("wifi", "ok", r ? `${r} dBm` : "OK", "WiFi link", wf);
    }
    // XIAO
    const xf = br ? [`${br.name} · bridge ${br.ver} · up ${br.up_s} s`, `IP ${br.ip} · port ${br.port}`,
      `from the Teensy: ${br.rx ?? "?"} good packets, ${br.bad} bad · ${br.drops} dropped to the PC`] : ["no status from the bridge"];
    if (brOk) set("xiao", "ok", br.mode === "ap" ? "OWN NET" : br.mode === "sim" ? "SIM" : "WIFI", "XIAO ESP32-S3 bridge", xf);
    else if (wifi && conn && !(dongle && !radioUp)) set("xiao", "warn", "NO STATUS", "XIAO ESP32-S3 bridge", xf, "Connected, but no bridge status for 4 s: is it running esp32_wifi_bridge? Re-upload it.");
    else if (ST.wifi.s === "bad") set("xiao", "unk", "?", "XIAO ESP32-S3 bridge", xf, dongle ? "Not reachable: see the radio link." : "Not reachable: see the WiFi link.");
    else set("xiao", "unk", "—", "XIAO ESP32-S3 bridge", xf);
    // power and ground to the XIAO: it runs = it has them
    const pwrUnk = ST.wifi.s === "bad" ? "If no bridge is found at all: check Teensy VIN → XIAO 5V and GND → GND, and that the power bank is on." : "";
    if (brOk) {
      set("x5v", "ok", "OK", "5 V · Teensy VIN → XIAO 5V", ["the XIAO is running, so it has power"]);
      set("xgnd", "ok", "OK", "GND · Teensy → XIAO", ["the XIAO is running, so it has a ground"]);
    } else {
      set("x5v", "unk", "—", "5 V · Teensy VIN → XIAO 5V", ["not measured: judged from the bridge running"], pwrUnk);
      set("xgnd", "unk", "—", "GND · Teensy → XIAO", ["not measured: judged from the bridge and the UART"], pwrUnk);
    }
    // UART: Teensy TX2 -> XIAO D7
    const tf = ["Teensy pin 8 (TX2) → XIAO D7 (RX, GPIO44), 1 Mbaud", `${f1(hz)} frames/s at the PC`];
    if (br) tf.push(`bridge counters: ${br.rx ?? "?"} good, ${br.bad} bad packets` + (R.bridge_bad != null ? ` (+${R.bridge_bad} bad in ${R.span_s} s)` : ""));
    if (!wifi || !conn) set("tx", "unk", "—", "UART · Teensy TX2 → XIAO RX", tf, wifi ? "" : "Not used over USB.");
    else if (!brOk) set("tx", "unk", "?", "UART · Teensy TX2 → XIAO RX", tf, "Needs the bridge first.");
    else if (hz < 1) set("tx", "bad", "NO DATA", "UART · Teensy TX2 → XIAO RX", tf,
      "The bridge runs but gets nothing from the Teensy. Check that the Teensy has power (power bank on, LED on pin 13 blinks) and runs teensy_imu_wifi, then check the wire Teensy pin 8 (TX2) → XIAO D7 and the GND wire.");
    else if ((R.bridge_bad || 0) > 2) set("tx", "warn", "BAD PKTS", "UART · Teensy TX2 → XIAO RX", tf,
      "Packets arrive at the bridge with bad checksums: poor GND between the boards, a long or loose wire, or a different LINK_BAUD in the two sketches.");
    else if (hz < 0.9 * E) set("tx", "warn", `${hz.toFixed(0)} Hz`, "UART · Teensy TX2 → XIAO RX", tf, `Fewer than ${E.toFixed(0)} frames/s arrive: weak WiFi (see the link) or a marginal UART wire.`);
    else set("tx", "ok", `${hz.toFixed(0)} Hz`, "UART · Teensy TX2 → XIAO RX", tf);
    // UART: XIAO D6 -> Teensy RX2 (ping)
    const rf = ["XIAO D6 (TX, GPIO43) → Teensy pin 7 (RX2)", "checked by a ping every 2 s ('p' → @pong)",
      C.pong_age_s != null ? `last answer ${C.pong_age_s.toFixed(0)} s ago` : "no answer yet",
      `${C.ping_unanswered || 0} ping(s) unanswered in a row`];
    if (bd.link_rx != null) rf.push(`Teensy counters: ${bd.link_rx} commands received, ${bd.link_bad} bad`);
    if (!conn) set("rx", "unk", "—", "UART · XIAO TX → Teensy RX2", rf);
    else if (!wifi) set("rx", "unk", "USB", "UART · XIAO TX → Teensy RX2", rf, "Commands go over USB now; this wire is not checked.");
    else if (C.pong_age_s != null && C.pong_age_s < 5) {
      if ((R.link_bad || 0) > 0) set("rx", "warn", "BAD CMDS", "UART · XIAO TX → Teensy RX2", rf, "Commands arrive, but some fail their checksum at the Teensy: check this wire and GND.");
      else set("rx", "ok", "OK", "UART · XIAO TX → Teensy RX2", rf);
    } else if ((C.ping_unanswered || 0) >= 2 && hz > 1) set("rx", "bad", "NO REPLY", "UART · XIAO TX → Teensy RX2", rf,
      "Frames arrive but the Teensy does not answer: commands do not reach it. Check the wire XIAO D6 → Teensy pin 7 (RX2). Without it Start / Stop do not work, and the SD card does not record.");
    else set("rx", "unk", "…", "UART · XIAO TX → Teensy RX2", rf);
    // Teensy, power bank, SD
    const inf = s.info || {};
    const nf = [inf.fw ? `firmware ${inf.fw} ${inf.ver}` : "firmware not reported yet", `${f1(hz)} frames/s`];
    if (bd.up_s) nf.push(`up ${bd.up_s} s · missed frames ${bd.missed} · longest loop ${bd.maxloop} µs`);
    if (teensy) set("teensy", "ok", `${hz.toFixed(0)} Hz`, "Teensy 4.1", nf);
    else if (conn && wifi && brOk) set("teensy", "bad", "SILENT", "Teensy 4.1", nf, "Nothing from the Teensy: see the TX2 → D7 wire and the power bank.");
    else set("teensy", "unk", "—", "Teensy 4.1", nf);
    set("pbank", teensy ? "ok" : "unk", teensy ? "ON" : "—", "Power bank → Teensy USB", ["powers the Teensy, the muxes and IMUs (3V3) and the XIAO (VIN)"],
      teensy ? "" : "If nothing answers: is the power bank on? Some power banks switch off at low current.");
    ST.usb = { ...ST.pbank, title: "USB cable · power bank → Teensy" };
    const sf = [`card ${bd.sd || "?"}`, bd.free_mb ? `${bd.free_mb} MB free (at power-up)` : "", bd.file ? `file ${bd.file}` : "",
      bd.ovr && +bd.ovr ? `${bd.ovr} buffer overruns in the last recording` : ""].filter(Boolean);
    if (!teensy || !bd.sd) set("sd", "unk", "—", "microSD card", sf);
    else if (bd.sd === "ok") set("sd", +bd.ovr ? "warn" : "ok", +bd.ovr ? "SLOW" : `${Math.round(bd.free_mb / 1024)} GB`, "microSD card", sf,
      +bd.ovr ? "The card was too slow for a moment and frames were lost on SD: use a fast card (A1/A2, exFAT)." : "");
    else if (bd.sd === "missing") set("sd", "bad", "NO CARD", "microSD card", sf, "No SD card (or not readable): recordings are then only the WiFi copy. Insert a FAT32 / exFAT card and power-cycle the Teensy.");
    else set("sd", "warn", "OFF", "microSD card", sf, "The firmware was built without SD logging (SD_LOG 0).");

    // IMUs, buses, muxes
    const pods = s.pods || [], diag = C.pod_diag || {};
    const W = C.wires || {}, wires = { fw: W.imu_rst != null, mux: (b) => (W.mux_rst || "")[b === "A" ? 0 : 1] === "1",
      pwr: (b) => (W.bus_pwr || "")[b === "A" ? 0 : 1] === "1" };
    if (ST.tx && ST.tx.s === "bad") acts("tx", [["teensy", "", "Reboot the Teensy"], ["bridge", "", "Restart the WiFi bridge"]]);
    if (ST.rx && ST.rx.s === "bad") acts("rx", [["bridge", "", "Restart the WiFi bridge"]]);
    if (ST.xiao && ST.xiao.s === "warn") acts("xiao", [["bridge", "", "Restart the WiFi bridge"]]);
    const bp = s.board_pods || [], ex = s.excluded_imus || [];
    ORDER.forEach((name, j) => {
      const bn = bp[j] || name;                    // the board's name of the IMU on this mux channel
      const pd = s.board_pods ? pods.find((x) => x.name === bn) : pods.find((x) => x.name === name) || pods[j];
      const b = j < 3 ? "A" : "B", ch = j % 3, where = `mux ${b} ch${ch}`, d = diag[name] || (pd && diag[pd.name]);
      const addr = d && d.addr && d.addr !== "-" ? "0x" + d.addr : "0x4A / 0x4B";
      const ae = svg && svg.querySelector(`[data-addr="${name}"]`); if (ae && ae.textContent !== addr) ae.textContent = addr;
      const facts = [`${where} · ${addr}`];
      if (pd && pd.hz != null) facts.push(`${pd.hz.toFixed(1)} reports/s at the Teensy`);
      // "Fresh" below 100 % is not a wiring sign: the BNO085 and the Teensy each run their own 100 Hz clock, which drift
      // against each other, so now and then two reports land in one frame and the first is replaced. The evidence for a
      // marginal contact is the IMU's own report rate at the Teensy and I2C errors on its bus.
      if (pd && pd.fresh_pct != null) facts.push(`new data in ${pd.fresh_pct.toFixed(0)} % of the last 120 frames` +
        (pd.fresh_pct < 97 ? " (below 100 %: the IMU's and the Teensy's 100 Hz clocks drift against each other; not a wiring fault)" : ""));
      if (d) facts.push(`last scan: ${d.state} (${Math.max(0, (C.now || 0) - d.t).toFixed(0)} s ago)`);
      const busErr = (R["i2c_" + b] || 0) > 0;
      if (ex.includes(bn)) {                       // left out of this setup: no state, no problem
        set("imu_" + name, "off", "EXCLUDED", `IMU${j + 1} · ${name}`, [`${where} · ${addr}`, "excluded from this setup: not checked, not shown, not recorded"],
          `${name} is left out. Include it again when it is plugged in and should be recorded.`);
        ST["imu_" + name].acts = [["include", bn, `Include ${name}`]];
        ST["q_" + name] = { ...ST["imu_" + name], title: `STEMMA QT cable ${where} → ${name}` };
        return;
      }
      let st, bg, fix = "";
      if (!teensy || !pd) { st = "unk"; bg = "—"; }
      else if (pd.ok && (pd.hz == null || pd.hz > 0.9 * E)) { st = "ok"; bg = pd.hz ? `${pd.hz.toFixed(0)} Hz` : "OK"; }
      else if (pd.ok) {
        st = "warn"; bg = `${pd.hz.toFixed(0)} Hz`;
        fix = busErr ? `${name} reports only ${pd.hz.toFixed(0)} of ${E} times a second and bus ${b} has I2C errors: a marginal contact. ` +
            `Press the STEMMA QT plugs on ${where} and on ${name}, or swap the cable.`
          : `${name} reports only ${pd.hz.toFixed(0)} of ${E} times a second (no I2C errors on bus ${b}): Reset ${name}; if it stays slow, replug its cable.`;
      } else {
        st = "bad";
        const ds = d && d.state;
        bg = { nomux: "NO MUX", noimu: "NOT FOUND", nostart: "NO DATA", lost: "LOST", reset: "RESETTING" }[ds] || "NOT OK";
        fix = ds === "nomux" ? `Mux ${b} itself does not answer: see bus ${b}.`
          : ds === "reset" ? `Bus ${b} is being power-cycled: ${name} starts again in about a second.`
          : ds === "nostart" ? (wires.fw ? `${name} answers at ${addr} but sends no quaternion: Reset ${name}${wires.pwr(b) ? `, or power-cycle bus ${b}` : ""}. If it stays, unplug and replug its cable.`
            : `${name} answers at ${addr} but sends no quaternion: unplug and replug its cable (this power-cycles the IMU), then Re-scan.`)
          : ds === "lost" ? `${name} stopped answering while running: a loose plug on ${where} or at the IMU. The firmware retries every 0.2 s.`
          : `No IMU at 0x4A or 0x4B behind ${where}: check the STEMMA QT cable ${where} → ${name} (both plugs fully in), or swap it with a neighbour's. Then Re-scan.` +
            (d ? "" : " Re-scan to get the firmware's reason.");
      }
      set("imu_" + name, st, bg, `IMU${j + 1} · ${name}`, facts, fix);
      if (st === "bad" && wires.fw) acts("imu_" + name, [["imu", name, `Reset ${name}`], wires.pwr(b) && ["pwr", b, `Power-cycle bus ${b}`]]);
      if (s.excluded_imus) ST["imu_" + name].acts = [...(ST["imu_" + name].acts || []), ["exclude", bn, `Exclude ${name}`]];
      ST["q_" + name] = { ...ST["imu_" + name], title: `STEMMA QT cable ${where} → ${name}` };
    });
    for (const b of ["A", "B"]) {
      const names = LAY[b].filter((n) => ST["imu_" + n].s !== "off"), ps = names.map((n) => ST["imu_" + n]);
      const okN = ps.filter((x) => x.s === "ok" || x.s === "warn").length;
      const nomux = names.every((n) => diag[n] && diag[n].state === "nomux");
      const pins = b === "B" ? "19 SCL / 18 SDA (Wire), 3V3 and GND from the right pin row (top)" : "16 SCL1 / 17 SDA1 (Wire1), GND from the right row (bottom), 3V3 from the left row";
      const err = R["i2c_" + b];
      const facts = [`Teensy pins ${pins}`, `${okN} of ${names.length} IMUs sending`];
      const tot = (bd.i2c_err || ",").split(",")[b === "A" ? 0 : 1];
      if (tot) facts.push(`I2C errors ${tot} total` + (err != null ? `, +${err} in the last ${R.span_s} s` : ""));
      let st, bg, fix = "";
      if (!names.length) { st = "off"; bg = "NOT USED"; facts.push("every IMU on this bus is excluded"); }
      else if (!teensy) { st = "unk"; bg = "—"; }
      else if (okN === 0) {
        st = "bad"; bg = nomux ? "NO MUX" : "BUS DOWN";
        fix = (wires.fw ? `Try the resets first, in this order: Recover bus ${b} (SCL clocks + START/STOP)${wires.mux(b) ? `, Reset Mux ${b}` : ""}${wires.pwr(b) ? `, Power-cycle bus ${b}` : ""}. If it stays down: ` : "") +
          `No IMU answers on bus ${b}: the fault is between the Teensy and Mux ${b}. Check the 4 wires (${pins}), that SDA / SCL are not swapped, and the mux address (A0–A2 open = 0x70). Then Re-scan.`;
        for (const n of names) {
          ST["imu_" + n] = { ...ST["imu_" + n], badge: "BUS DOWN", fix: `Bus ${b} is down: fix that first.` };
          ST["q_" + n] = { ...ST["q_" + n], s: "unk", fix: `Bus ${b} is down: fix that first.` };
        }
      } else if ((err || 0) > 0) {
        st = "warn"; bg = `+${err} err`;
        fix = `I2C errors are rising on bus ${b}: a contact is marginal. Press the plugs on the Teensy side and on Mux ${b}; keep the cable short.`;
      } else { st = "ok"; bg = `${okN}/${names.length}`; }
      set("bus" + b, st, bg, `Bus ${b} · Teensy → Mux ${b}`, facts, fix);
      if (st === "bad" && wires.fw) acts("bus" + b, [["bus", b, `Recover bus ${b}`], wires.mux(b) && ["mux", b, `Reset Mux ${b}`], wires.pwr(b) && ["pwr", b, `Power-cycle bus ${b}`]]);
      ST["mux" + b] = { ...ST["bus" + b], title: `Mux ${b} · PCA9546A · 0x70` };
    }
    if (imuOff()) for (const k of Object.keys(ST)) if (k !== "pc")
      ST[k] = { s: "off", badge: "OFF", title: ST[k].title, facts: ["IMU recording is off: not connected, checked or recorded"],
        fix: "Turn on Record IMU (Settings, IMU recording) to use the IMU set." };
    computeEmg();
  }
  function computeEmg() {
    const m = S && S.emg;
    if (!emgOn()) return;
    const cfg = m.cfg || {}, host = cfg.host || "127.0.0.1", list = emgPaired();
    const local = /^(127\.0\.0\.1|localhost|::1)$/i.test(host);
    const sf = [`Trigno SDK at ${host} (ports 50040 / 50043 / 50044)`, m.version || "", m.error && !m.connected ? "last error: " + m.error : ""].filter(Boolean);
    if (m.connected) set("emgsdk", "ok", "OK", "Trigno Control Utility · Trigno SDK", sf);
    else if (m.busy) set("emgsdk", "warn", m.busy_text ? "STARTING" : "…", "Trigno Control Utility · Trigno SDK", sf,
      m.busy_text ? "Starting the Trigno Control Utility (about 8 s)." : "Connecting.");
    else {
      set("emgsdk", m.error ? "bad" : "unk", m.error ? "NO SDK" : "—", "Trigno Control Utility · Trigno SDK", sf,
        m.error ? (local ? (cfg.tcu_auto !== false ? "Connect starts the Trigno Control Utility. If it still fails: is the base station's USB cable in and its power on? Is EMGworks closed?"
          : "Start the Trigno Control Utility, or turn on 'Start the Trigno Control Utility on Connect' in Settings → Delsys EMG.")
          : `Nothing answers at ${host}: is the Trigno Control Utility running on that PC, and port 50040 open in its firewall?`)
          : "Not connected yet.");
      emgAct("emgsdk", "Connect EMG");
      if (m.tcu_hung && local && m.tcu_found !== false) {
        ST.emgsdk.fix = "The Trigno Control Utility is open but does not answer. Restart utility closes it, starts it again and connects.";
        ST.emgsdk.acts.push(["emgrestart", "", "Restart utility"]);
      }
    }
    const bf = m.connected ? [m.base.serial, m.base.firmware, m.rates && m.rates.emg_hz ? `EMG ${m.rates.emg_hz} Hz · AUX ${m.rates.aux_hz} Hz` : ""].filter(Boolean)
      : ["not connected"];
    const act = list.filter((x) => x.active).length;
    if (m.connected) set("emgbase", "ok", `${act}/${list.length} ON`, "Delsys Trigno base station", bf.concat([`${list.length} sensor(s) paired, ${act} active`]),
      list.length ? "" : "No sensor is paired: pair them in the Trigno Control Utility (Pair button, then hold the sensor on the magnet).");
    else set("emgbase", "unk", "—", "Delsys Trigno base station", bf, ST.emgsdk.s === "bad" ? "Needs the Trigno SDK first." : "");
    if (m.connected && !list.length) ST.emgbase = { ...ST.emgbase, s: "warn", badge: "NO SENSOR" };
    const age = m.sensors_age_s;
    for (const x of list) {
      const k = "emg_" + x.slot, title = `EMG sensor ${x.slot} · ${emgName(x.slot)}`;
      const f = [`slot ${x.slot}${x.type ? ` · type ${x.type}` : ""}${x.mode ? ` · ${x.mode}` : ""}`,
        x.emg_channels != null ? `${x.emg_channels} EMG + ${x.aux_channels} AUX channel(s)` : "",
        m.running ? "base streaming: state from the last check before it started" : age != null ? `checked ${age.toFixed(0)} s ago (SENSOR ${x.slot} ACTIVE?)` : ""].filter(Boolean);
      if (!m.connected) set(k, "unk", "—", title, f);
      else if (x.active) set(k, "ok", m.running ? "LIVE" : "ON", title, f);
      else set(k, "bad", "NOT ACTIVE", title, f, `Sensor ${x.slot} is paired but not active: switch it on (lift it off the charger / magnet), check its battery, and keep it in range of the base. This updates every 3 s. Not using sensor ${x.slot} (for example an old pairing left on the base)? Exclude it: it is then no longer expected. Settings → Delsys EMG brings it back.`);
      // a sensor that is not used can be taken out of the check (settings delsys.exclude); own action name, see onAct
      if (m.connected) ST[k].acts = [["emgexclude", String(x.slot), `Exclude sensor ${x.slot}`]];
    }
    const exN = (cfg.exclude || []).length;
    if (exN && ST.emgbase) ST.emgbase.facts = ST.emgbase.facts.concat([`excluded (not expected): slot ${(cfg.exclude || []).join(", ")} · Settings → Delsys EMG to include`]);
  }

  // ---------------- paint ----------------
  const esc = (t) => String(t ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  function paint() {
    for (const g of svg.querySelectorAll("[data-k]")) {
      const st = ST[g.dataset.k], s = st ? st.s : "unk";
      g.classList.remove("st-ok", "st-warn", "st-bad", "st-unk", "st-off");
      g.classList.add("st-" + s);
      g.classList.toggle("sel", g.dataset.k === sel);
      const b = g.querySelector(".cx-badge");
      if (b && st && b.textContent !== (st.badge || "—")) b.textContent = st.badge || "—";
      let t = g.querySelector("title"); if (!t) t = el("title", {}, g);
      const tt = st ? `${st.title}: ${st.badge || s}${st.fix ? "\n" + st.fix : ""}` : "";
      if (t.textContent !== tt) t.textContent = tt;
    }
    // tiles
    const USE = ORDER.filter((n) => ST["imu_" + n].s !== "off"), nEx = ORDER.length - USE.length;   // IMUs in use
    const imuOk = USE.filter((n) => ST["imu_" + n].s === "ok").length;
    const linkKeys = ["wifi", "tx", "rx"], linkOk = linkKeys.filter((k) => ST[k].s === "ok").length;
    const worst = (all) => { const keys = all.filter((k) => ST[k].s !== "off");
      return keys.some((k) => ST[k].s === "bad") ? "bad" : keys.some((k) => ST[k].s === "warn") ? "warn" : keys.length && keys.every((k) => ST[k].s === "ok") ? "ok" : "unk"; };
    const firstFix = (keys) => { const k = keys.find((x) => ST[x].s === "bad") || keys.find((x) => ST[x].s === "warn"); return k ? `${ST[k].title}: ${ST[k].badge}` : ""; };
    const iOff = imuOff();
    const tiles = iOff ? [["teensy", "IMU set", "", "Off", "IMU recording is off (Settings)"]] : [
      ["wifi", ST.wifi.title.startsWith("Radio") ? "Radio link" : "WiFi link", worst(["wifi", "xiao"]), ST.wifi.s === "ok" ? `OK · ${ST.wifi.badge}` : ST.wifi.badge, ST.xiao.facts[0] || ""],
      ["tx", "Teensy ↔ bridge", worst(["tx", "rx"]), `${linkOk}/3 OK`, firstFix(["tx", "rx"]) || "TX2 → D7 and D6 → RX2"],
      ["imu_" + (USE.find((n) => ST["imu_" + n].s === "bad") || USE[0] || ORDER[0]), "IMU", worst([...ORDER.map((n) => "imu_" + n), "busA", "busB"]),
        `${imuOk} / ${USE.length} OK`, (USE.filter((n) => ST["imu_" + n].s !== "ok").map((n) => `${n} ${ST["imu_" + n].badge}`).join(" · ") || (USE.length ? "all sending" : "no IMU in use")) +
          (nEx ? ` · ${nEx} excluded` : "")],
      ["sd", "SD card", ST.sd.s, ST.sd.badge, ST.sd.facts[0] || ""],
    ];
    const eOn = emgOn(), eKeys = eOn ? ["emgsdk", "emgbase", ...emgPaired().map((x) => "emg_" + x.slot)] : [];
    const eList = emgPaired(), eAct = eList.filter((x) => ST["emg_" + x.slot] && ST["emg_" + x.slot].s === "ok").length;
    const emgOk = !eOn || (eKeys.every((k) => ST[k].s === "ok") && eList.length > 0);
    if (eOn) tiles.push([ST.emgsdk.s !== "ok" ? "emgsdk" : (eKeys.find((k) => ST[k].s === "bad") || "emgbase"), "Delsys EMG", worst(eKeys),
      ST.emgsdk.s === "ok" ? `${eAct} / ${eList.length} ON` : ST.emgsdk.badge,
      ST.emgsdk.s !== "ok" ? "Trigno Control Utility" : eList.filter((x) => ST["emg_" + x.slot].s !== "ok").map((x) => `${emgName(x.slot)} ${ST["emg_" + x.slot].badge}`).join(" · ") || "all active"]);
    $("connTiles").style.setProperty("--n", tiles.length);
    const th = tiles.map(([k, label, s, big, small]) => `<button class="ctile ${s}" data-k="${k}"><span class="ctl">${esc(label)}</span>` +
      `<span class="ctb"><i class="dot"></i>${esc(big)}</span><span class="cts">${esc(small)}</span></button>`).join("");
    if ($("connTiles").dataset.h !== th) {
      $("connTiles").dataset.h = th; $("connTiles").innerHTML = th;
      for (const b of $("connTiles").querySelectorAll("[data-k]")) b.onclick = () => select(b.dataset.k);
    }
    const all = iOff ? emgOk : USE.length > 0 && imuOk === USE.length && linkOk === 3 && ST.sd.s === "ok" && emgOk;
    const conn = S && S.link && S.link.connected;
    const pill = $("connPill");
    pill.textContent = iOff ? "IMU OFF" + (eOn ? ` · EMG ${ST.emgsdk.s === "ok" ? `${eAct}/${eList.length}` : ST.emgsdk.badge}` : "") : all ? "ALL CONNECTED" : `LINK ${linkOk}/3 · IMU ${imuOk}/${USE.length} · SD ${ST.sd.s === "ok" ? "OK" : ST.sd.badge}` +
      (eOn ? ` · EMG ${ST.emgsdk.s === "ok" ? `${eAct}/${eList.length}` : ST.emgsdk.badge}` : "");
    pill.className = "pill " + (iOff ? (!eOn ? "" : emgOk ? "good" : "warn") : all ? "good" : conn ? "warn" : "bad");
    if (window.FlowMark) window.FlowMark("connect", all);
    // problem list
    const order = ["wifi", "xiao", "x5v", "xgnd", "tx", "rx", "teensy", "pbank", "sd", "busA", "busB", ...ORDER.map((n) => "imu_" + n), ...eKeys];
    const probs = order.filter((k) => ST[k] && (ST[k].s === "bad" || ST[k].s === "warn") && ST[k].badge !== "BUS DOWN");
    const key = probs.map((k) => k + ST[k].s + ST[k].badge + (ST[k].acts || []).length).join("|") + (conn ? "c" : "") + (S && S.state) + (iOff ? "o" : "");
    if (key !== lastProbs) {
      lastProbs = key;
      $("connProblems").innerHTML = probs.length ? probs.map((k) => {
        const st = ST[k];
        return `<li class="cx-prob ${st.s}" data-k="${k}"><b>${esc(st.title)}</b><span class="pill ${st.s === "bad" ? "bad" : "warn"}">${esc(st.badge)}</span><p>${esc(st.fix)}</p>${actHtml(st)}</li>`;
      }).join("") : `<li class="cx-none">${conn || (eOn && ST.emgsdk.s === "ok") ? "No problem found on any link." : iOff ? "IMU recording is off: nothing to check here." : "Connect a board to check it."}</li>`;
    }
    detail();
    const C = (S && S.conn) || {};
    $("connScan").textContent = iOff ? "IMU recording off" : (C.scan_t ? `last IMU scan ${Math.max(0, C.now - C.scan_t).toFixed(0)} s ago` : "no IMU scan seen since connecting") +
      (S && S.board_age_s != null ? ` · Teensy status ${S.board_age_s.toFixed(0)} s old` : "");
    const idle = S && S.state === "idle";
    $("btnConnScan").disabled = !idle;
    // one automatic scan on a connected, idle board whose start-up lines were missed (only when commands get through).
    // A scan restarts every IMU (new heading: the spine calibration would no longer fit), so not when all of them
    // already run: then the board's status line says enough.
    const allOk = S.board_ok_used != null ? S.board_ok_used : S.board && /^1+$/.test(S.board.ok || "");   // of the IMUs in use
    if (!autoScan && idle && !allOk && !C.scan_t && C.pong_age_s != null && C.pong_age_s < 5) { autoScan = true; scan(true); }
    if (!conn) autoScan = false;
  }
  function detail() {
    const box = $("connDetail"), st = sel && ST[sel];
    if (!st) { box.classList.add("hidden"); box.dataset.h = ""; return; }
    box.classList.remove("hidden");
    const html = `<div class="cx-dh"><b>${esc(st.title)}</b><span class="pill ${st.s === "ok" ? "good" : st.s === "unk" || st.s === "off" ? "" : st.s}">${esc(st.badge || st.s)}</span>` +
      `<button class="btn small ghost" id="connDetailX" title="Close" aria-label="Close"><i class="ic ic-x" aria-hidden="true"></i></button></div>` +
      `<ul>${st.facts.map((f) => `<li class="mono">${esc(f)}</li>`).join("")}</ul>` + (st.fix ? `<p class="cx-fix">${esc(st.fix)}</p>` : "") + actHtml(st);
    if (box.dataset.h !== html) { box.dataset.h = html; box.innerHTML = html; $("connDetailX").onclick = () => select(null); }
  }
  function actHtml(st) {
    const soft = (w) => w === "exclude" || w === "include" || /^emg/.test(w);   // settings / EMG actions: also with no board connected
    const conn = S && S.link && S.link.connected;
    const list = (st.acts || []).filter(([w]) => conn || soft(w));
    return list.length ? `<div class="cx-acts">${list.map(([w, t, l]) =>
      `<button class="btn small ghost" data-rst="${w}" data-tgt="${esc(t)}" data-label="${esc(l)}">` +
      `<i class="ic ${w === "exclude" || w === "emgexclude" ? "ic-x" : w === "include" ? "ic-check" : "ic-reset"}" aria-hidden="true"></i>${esc(l)}</button>`).join("")}</div>` : "";
  }
  function onAct(e) {
    const b = e.target.closest("[data-rst]"); if (!b) return false;
    e.stopPropagation();
    if (b.dataset.rst === "emgconnect") {
      b.disabled = true;
      H_.api("/api/emg/action", { action: "connect" }).then(() => H_.toast("Connected to the Trigno SDK"))
        .catch((er) => H_.toast(er.message, "bad")).finally(() => { b.disabled = false; });
      return true;
    }
    if (b.dataset.rst === "emgrestart") {
      b.disabled = true;
      H_.api("/api/emg/action", { action: "restart_tcu" }).then(() => H_.toast("Trigno Control Utility restarted and connected"))
        .catch((er) => H_.toast(er.message, "bad")).finally(() => { b.disabled = false; });
      return true;
    }
    if (b.dataset.rst === "emgexclude") {
      b.disabled = true;
      H_.api("/api/emg/exclude", { slot: +b.dataset.tgt, exclude: true })
        .then(() => { H_.toast(`Sensor ${b.dataset.tgt} excluded: no longer expected or recorded (Settings → Delsys EMG to include it again)`); select(null); })
        .catch((er) => H_.toast(er.message, "bad")).finally(() => { b.disabled = false; });
      return true;
    }
    if (b.dataset.rst === "exclude" || b.dataset.rst === "include") {
      const out = b.dataset.rst === "exclude", name = b.dataset.tgt;
      b.disabled = true;
      H_.api("/api/sensors/exclude", { kind: "imu", name, exclude: out })
        .then(() => H_.toast(out ? `${name} excluded: not checked, shown or recorded until you include it again` : `${name} is in use again`))
        .catch((er) => H_.toast(er.message, "bad")).finally(() => { b.disabled = false; });
      return true;
    }
    if (window.hwReset) window.hwReset(b.dataset.rst, b.dataset.tgt, b.dataset.label);
    return true;
  }
  $("connDetail").addEventListener("click", onAct);
  function select(k) { sel = k; if (svg) paint(); }
  function highlight(k, on) { if (svg) for (const g of svg.querySelectorAll(`[data-k="${k}"]`)) g.classList.toggle("hl", on); }
  async function scan(auto) {
    const j = await H_.api("/api/command", { cmd: "r" }).catch((e) => { H_.toast(e.message, "bad"); return null; });
    if (j && !auto) H_.toast("Re-scanning the IMUs: each one reports OK or why not (a few seconds)");
  }

  window.connRender = function (status, helpers) {
    S = status; H_ = helpers;
    if (!$("connMap")) return;
    if (!svg) build();
    buildEmg();
    compute();
    paint();
  };
  $("btnConnScan").onclick = () => {
    if (S && S.spine_cal_rev != null && !confirm("Re-scanning restarts every IMU, so their headings change and the spine calibration " +
      "(step 3) has to be done again.\n\nRe-scan the IMUs?")) return;
    scan(false);
  };
  const pl = $("connProblems");
  pl.addEventListener("mouseover", (e) => { const li = e.target.closest("[data-k]"); if (li) highlight(li.dataset.k, true); });
  pl.addEventListener("mouseout", (e) => { const li = e.target.closest("[data-k]"); if (li) highlight(li.dataset.k, false); });
  pl.addEventListener("click", (e) => { if (onAct(e)) return; const li = e.target.closest("[data-k]"); if (li) select(li.dataset.k); });
})();
