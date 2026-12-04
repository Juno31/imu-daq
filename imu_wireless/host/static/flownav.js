// Experiment workflow strip in the top bar of every page (same look and API as the IMU DAQ GUI's nav.js):
// 1 Connect & check · 2 Session & participant · 3 Calibration (per participant: a jig alignment, b still hold,
// c forward bend, d EMG offset) · 4 Task recording · 5 MVC / RVC (EMG only, mvc.js; after the tasks) · 6 Data review. Steps 1-5 are views of the main
// page (/#route), 6 is its own page. The six-face sensor calibration view (#sensorcal) is hidden from the workflow
// (2026-12-04: its result is not applied to recordings yet; host/sensor_correction.py is a command-line tool). Each page writes what is done into
// localStorage "imuwl.flow"; every page shows it.
(function () {
  const STEPS = [
    { key: "connect", n: 1, label: "Connect & check", href: "/#connect" },
    { key: "session", n: 2, label: "Session & participant", href: "/#session", subs: [["session", "a", "Session"], ["participant", "b", "Participant"]] },
    { key: "cal", n: 3, label: "Calibration", href: "/#cal", subs: [["cal-jig", "a", "Jig alignment"], ["cal-still", "b", "Still hold"], ["cal-bend", "c", "Forward bend"]] },
    { key: "record", n: 4, label: "Task recording", href: "/#record" },
    { key: "mvc", n: 5, label: "MVC / RVC", href: "/#mvc" },
    { key: "review", n: 6, label: "Data review", href: "/review" },
  ];
  const read = () => { try { return JSON.parse(localStorage.getItem("imuwl.flow") || "{}") || {}; } catch { return {}; } };

  function stepState(st, done) {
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
        `<span class="fn">${s.done ? '<i class="ic ic-check" aria-hidden="true"></i>' : st.n}</span><span class="fl">${st.label}</span>` +
        (s.part && !s.done ? `<span class="fp">${s.part}</span>` : "") + `</a>`;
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
      window.addEventListener("storage", (e) => { if (e.key === "imuwl.flow") draw(); });
      window.addEventListener("flowchange", draw);
    },
  };
})();
