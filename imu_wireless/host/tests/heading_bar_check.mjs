// The heading bar's x closes it with one click (static/headingbar.js). Run: node tests/heading_bar_check.mjs
// Each check replays the status messages the GUI gets (about 10 a second) and counts the clicks on the x that are
// needed until the bar stays away. Prints one line per check, exits 1 on a fail.
import { createRequire } from "node:module";
const { create, BURST_S } = createRequire(import.meta.url)("../static/headingbar.js");

let fails = 0;
const check = (id, what, ok, got = "") => { console.log(`${ok ? "PASS" : "FAIL"}  ${id}  ${what}${ok ? "" : "  -> " + got}`); if (!ok) fails++; };
const restart = (imus, waiting = false) => ({ group: "restart", imus, waiting });
const done = (when) => ({ group: "done:" + when, imus: [], waiting: false });
// replay [t, cond] steps; a user who clicks the x whenever the bar shows: how many clicks?
function clicks(hb, steps) { let n = 0; for (const [t, c] of steps) if (hb.visible(c, t)) { hb.close(c, t); n++; } return n; }
const ticks = (t0, t1, c) => { const o = []; for (let t = t0; t < t1 - 1e-9; t += 0.1) o.push([+t.toFixed(1), c]); return o; };

// K1  bus A power loss: T1, T12, T7 turn up one after the other -> one click
{
  const hb = create();
  const n = clicks(hb, [...ticks(0, 0.8, restart(["T1"])), ...ticks(0.8, 1.6, restart(["T1", "T12"])), ...ticks(1.6, 30, restart(["T1", "T7", "T12"]))]);
  check("K1", "three IMUs restart within 2 s: one click closes the bar", n === 1, `${n} clicks`);
}
// K2  the same bar, status messages keep coming: stays closed
{
  const hb = create();
  const n = clicks(hb, ticks(0, 120, restart(["T7"])));
  check("K2", "closed bar stays closed over 1200 status messages", n === 1 && hb.isClosed(), `${n} clicks`);
}
// K3  an IMU restarts later than BURST_S after the close: the bar comes back once
{
  const hb = create();
  const n = clicks(hb, [...ticks(0, BURST_S + 5, restart(["T7"])), ...ticks(BURST_S + 5, BURST_S + 40, restart(["T7", "T12"]))]);
  check("K3", `a restart ${BURST_S + 5} s after the close shows the bar again (one more click)`, n === 2, `${n} clicks`);
}
// K4  joins keep the burst open: each within BURST_S of the one before
{
  const hb = create();
  const n = clicks(hb, [...ticks(0, 10, restart(["T1"])), ...ticks(10, 20, restart(["T1", "T7"])), ...ticks(20, 60, restart(["T1", "T7", "T12"]))]);
  check("K4", "restarts 10 s apart count as one event", n === 1, `${n} clicks`);
}
// K5  the list gets shorter (one IMU restored): still closed
{
  const hb = create();
  const n = clicks(hb, [...ticks(0, 5, restart(["T1", "T7"])), ...ticks(5, 60, restart(["T7"]))]);
  check("K5", "closed for T1, T7; T1 restored: stays closed", n === 1, `${n} clicks`);
}
// K6  closed before the 3 s stand: shows while the stand runs, closed again when it ends without a result
{
  const hb = create();
  hb.close(restart(["T7"]), 0);
  const a = hb.visible(restart(["T7"]), 1), b = hb.visible(restart(["T7"], true), 2), c = hb.visible(restart(["T7"]), 30);
  check("K6", "closed, then the stand starts: shown during the stand only", !a && b && !c, JSON.stringify([a, b, c]));
}
// K7  x during the stand: one click, and it stays closed after the stand
{
  const hb = create();
  const n = clicks(hb, [...ticks(0, 3, restart(["T7"], true)), ...ticks(3, 20, restart(["T7"]))]);
  check("K7", "x during the 3 s stand closes it with one click", n === 1, `${n} clicks`);
}
// K8  "Heading restored": one click (before: back at the next status message, for 8 s)
{
  const hb = create();
  const n = clicks(hb, ticks(0, 8, done(1000)));
  check("K8", "x on Heading restored closes it with one click", n === 1, `${n} clicks`);
}
// K9  a closed restart bar does not hide "Heading restored"; nothing to show forgets the close
{
  const hb = create();
  hb.close(restart(["T7"]), 0);
  const a = hb.visible(done(1000), 5), b = hb.visible(null, 14), c = hb.isClosed(), d = hb.visible(restart(["T7"]), 15);
  check("K9", "restored shows after a closed bar; the next restart of the same IMU shows again", a && !b && !c && d, JSON.stringify([a, b, c, d]));
}
// K10 the same IMU restarts again right after "Heading restored" (no gap with nothing to show): shown
{
  const hb = create();
  hb.close(restart(["T7"]), 0);
  hb.visible(done(1000), 5);
  const a = hb.visible(restart(["T7"]), 6);
  check("K10", "restart straight after Heading restored is shown", a, String(a));
}
// K11 another kind of message (jig alignment lost) is not hidden by a closed restart bar, and closes with one click
{
  const hb = create();
  hb.close(restart(["T7"]), 0);
  const jig = { group: "jig:before_still", imus: ["T1"], waiting: false };
  const a = hb.visible(jig, 1), n = clicks(hb, ticks(1, 30, jig));
  check("K11", "jig-lost bar shows after a closed restart bar, one click closes it", a && n === 1, `${a} ${n}`);
}
// K12 reopen (the Heading line in Task recording)
{
  const hb = create();
  hb.close(restart(["T7"]), 0); hb.reopen();
  check("K12", "reopen shows the bar again", hb.visible(restart(["T7"]), 1) && !hb.isClosed());
}
process.exit(fails ? 1 : 0);
