// Heading bar (#headingBar, app.js renderHeading): when is it shown, and what does its x close?
// One click on the x closes it, whatever it shows. Before this file a closed bar came straight back, so it took
// several clicks (user, 2026-12-08: "I have to click three times to close popup"):
//   - bus A loses power and T1, T7, T12 come back one after the other within a second or two: each one changed the
//     bar's title, and a new title counted as a new bar;
//   - during the 3 s stand and on "Heading restored" the x hid the bar only until the next status message (~0.1 s).
// Rules:
//   - closed for some IMUs: stays closed for those IMUs (also when one of them is restored and the list gets shorter);
//   - more IMUs restart within BURST_S of the close (or of the last one that joined): same event, stays closed;
//   - an IMU restarts later than that: the bar comes back (its heading is wrong and the user has not seen it);
//   - closed before the 3 s stand: it shows while the stand runs (a Start press is never blind) and is closed again
//     after it; closed during the stand: stays closed; "Heading restored" shows once, its x closes it for good.
// Plain script (window.HeadingBar) that Node can load too: tests/heading_bar_check.mjs.
(function (root) {
  const BURST_S = 15;
  // what the bar shows: null = nothing, or {group, imus, waiting}
  //   group    "restart" | "jig:<stage>" | "done:<when>"   (what kind of message; a different group is a different bar)
  //   imus     the IMUs it names
  //   waiting  the 3 s stand is running
  function create() {
    let closed = null;                              // {group, imus: Set, stand, t}
    const covers = (c) => !!closed && !!c && closed.group === c.group;
    return {
      BURST_S,
      visible(c, now) {
        if (!c) { closed = null; return false; }    // nothing to say: the next message is a new one
        if (!covers(c)) { closed = null; return true; }   // another message ("Heading restored" after a restart, ...): show it
        const extra = (c.imus || []).filter((n) => !closed.imus.has(n));
        if (extra.length) {
          if (now - closed.t > BURST_S) { closed = null; return true; }   // a later restart: show it
          extra.forEach((n) => closed.imus.add(n)); closed.t = now;      // the same power loss: still closed
        }
        return !!c.waiting && !closed.stand;
      },
      close(c, now) {
        closed = c ? { group: c.group, imus: new Set(c.imus || []), stand: !!c.waiting, t: now } : null;
      },
      reopen() { closed = null; },
      isClosed() { return !!closed; },
    };
  }
  const api = { create, BURST_S };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.HeadingBar = api;
})(typeof window !== "undefined" ? window : globalThis);
