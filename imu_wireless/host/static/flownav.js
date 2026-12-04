// Experiment workflow strip in the top bar of every page (same look and API as the IMU DAQ GUI's nav.js):
// 1 Connect & check · 2 Sensor calibration (six-face jig, per board) · 3 Session · 4 Participant ·
// 5 MVC / RVC (EMG only, mvc.js) · 6 Calibration (per participant: a jig alignment, b still hold, c forward bend) ·
// 7 Task recording · 8 Data review. Steps 1-7 are views of the main page (/#route), 8 is its own page. Each page writes what is done into
// localStorage "imuwl.flow"; every page shows it.
(function () {
  const STEPS = [
    { key: "connect", n: 1, label: "Connect & check", href: "/#connect" },
    { key: "sensorcal", n: 2, label: "Sensor calibration", href: "/#sensorcal" },
    { key: "session", n: 3, label: "Session", href: "/#session" },
    { key: "participant", n: 4, label: "Participant", href: "/#participant" },
    { key: "mvc", n: 5, label: "MVC / RVC", href: "/#mvc" },
    { key: "cal", n: 6, label: "Calibration", href: "/#cal", subs: [["cal-jig", "a", "Jig alignment"], ["cal-still", "b", "Still hold"], ["cal-bend", "c", "Forward bend"]] },
    { key: "record", n: 7, label: "Task recording", href: "/#record" },
    { key: "review", n: 8, label: "Data review", href: "/review" },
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
