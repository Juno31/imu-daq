// Experiment workflow strip in the top bar of every page (same look and API as the IMU DAQ GUI's nav.js):
// 1 Connect & check · 2 Session & participant · 3 Calibration (per participant: a jig alignment, b still hold,
// c forward bend, d EMG offset) · 4 Task recording · 5 MVC / RVC (EMG only, mvc.js; after the tasks) · 6 Data review. Steps 1-5 are views of the main
// page (/#route), 6 is its own page. The six-face sensor calibration view (#sensorcal) is hidden from the workflow
// (2026-12-04: its result is not applied to recordings yet; host/sensor_correction.py is a command-line tool). Each page writes what is done into
// localStorage "imuwl.flow"; every page shows it.
// Geometry rule (2026-12-04, user: "Top nav layout shouldn't shift when changing steps"): a step chip's width
// depends only on the window width, never on which step is current or done (same weight, padding, badge and
// label in every state; ui.css "step strip geometry").
(function () {
  const STEPS = [
    { key: "connect", n: 1, label: "Connect & check", short: "Connect", href: "/#connect" },
    { key: "session", n: 2, label: "Session & participant", short: "Session", href: "/#session" },
    { key: "cal", n: 3, label: "Calibration", short: "Calib.", href: "/#cal", subs: [["cal-jig", "a", "Jig alignment"], ["cal-still", "b", "Still hold"], ["cal-bend", "c", "Forward bend"]] },
    { key: "record", n: 4, label: "Task recording", short: "Tasks", href: "/#record" },
    { key: "mvc", n: 5, label: "MVC / RVC", short: "MVC", href: "/#mvc" },
    { key: "review", n: 6, label: "Data review", short: "Review", href: "/review" },
  ];
  const read = () => { try { return JSON.parse(localStorage.getItem("imuwl.flow") || "{}") || {}; } catch { return {}; } };

  // Record IMU off (Settings; app.js writes "imuwl.imuoff"): the calibration step has no IMU sub-steps to count
  const imuOff = () => { try { return localStorage.getItem("imuwl.imuoff") === "1"; } catch { return false; } };
  function stepState(st, done) {
    if (st.subs && imuOff()) return { done: false, part: "" };
    if (st.subs) {
      const n = st.subs.filter(([k]) => done[k]).length;
      return { done: n === st.subs.length, part: `${n}/${st.subs.length}` };
    }
    return { done: !!done[st.key], part: "" };
  }
  function render(el, current) {
    const done = read();
    const curStep = current;
    el.innerHTML = STEPS.map((st) => {
      const s = stepState(st, done);
      const cls = ["fstep", s.done ? "done" : "", st.key === curStep ? "cur" : ""].join(" ").trim();
      return `<a class="${cls}" href="${st.href}" data-key="${st.key}" title="${st.label}${s.part ? " · " + s.part + " done" : ""}">` +
        `<span class="fn">${s.done ? '<i class="ic ic-check" aria-hidden="true"></i>' : st.n}</span>` +
        `<span class="fl"><span class="fll">${st.label}</span><span class="fls">${st.short}</span></span>` +
        // a step with sub-steps always keeps its "n/m" slot (hidden once done), so finishing it doesn't resize the strip
        (s.part ? `<span class="fp${s.done ? " gone" : ""}">${s.part}</span>` : "") + `</a>`;
    }).join('<i class="fsep" aria-hidden="true">›</i>');
  }
  function renderSubs(el, current) {
    const done = read(), st = STEPS.find((s) => s.key === "cal");
    el.innerHTML = st.subs.map(([k, l, name]) =>
      `<a class="esub${k === current ? " cur" : ""}${done[k] ? " done" : ""}" href="/#${k}"><span class="fn">${done[k] ? '<i class="ic ic-check" aria-hidden="true"></i>' : st.n + l}</span>${name}</a>`).join("");
  }
  window.FlowNav = {
    STEPS, read,
    mark(key, on) {
      const d = read();
      if (!!d[key] === !!on) return;
      d[key] = !!on;
      try { localStorage.setItem("imuwl.flow", JSON.stringify(d)); } catch { /* private mode */ }
      window.dispatchEvent(new Event("flowchange"));
    },
    mount(el, current, subsEl) {
      const draw = () => { render(el, window.FlowNav.current || current); if (subsEl) renderSubs(subsEl, window.FlowNav.current || current); };
      window.FlowNav.current = current;
      window.FlowNav.redraw = draw;
      draw();
      window.addEventListener("storage", (e) => { if (e.key === "imuwl.flow" || e.key === "imuwl.imuoff") draw(); });
      window.addEventListener("flowchange", draw);
    },
  };
})();
