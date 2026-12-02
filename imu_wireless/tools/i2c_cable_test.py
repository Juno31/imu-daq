"""I2C cable test on the real Teensy over USB: python tools/i2c_cable_test.py COM5 [seconds] [label]
(close the GUI and serial monitors first). Checks that both muxes and all six IMUs run cleanly on the present wiring:
 1. streaming at 400 kHz for [seconds] (default 180): report rate per IMU, I2C errors per bus, dropouts, loop time
 2. start-up at 100 kHz, 5 times: restart all IMUs ('r'), time until all six run again
 3. one bus recovery per bus (#Ra, #Rb): the bus must come back with 0 clocks needed
Run it once on known-good wiring and once on the new cables, and compare the summaries."""
import re, statistics, sys, time
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM5"
SECS = int(sys.argv[2]) if len(sys.argv) > 2 else 180
LABEL = sys.argv[3] if len(sys.argv) > 3 else ""
NAMES = ["T1", "T7", "T12", "L3", "L5", "S2"]

def open_port(wait=30):
    t0 = time.time()
    while time.time() - t0 < wait:
        try:
            return serial.Serial(PORT, 115200, timeout=0.05)
        except serial.SerialException:
            time.sleep(0.5)
    raise SystemExit(f"{PORT} did not come back within {wait} s")


s = open_port()
buf = b""
last = {}
drops = []                                   # USB drops and Teensy restarts (up_s going back)
errsum = [0, 0]                              # I2C errors per bus, summed over restarts


def lines(secs):
    global buf, s
    out = []
    t0 = time.time()
    while time.time() - t0 < secs:
        try:
            buf += s.read(4096)
        except serial.SerialException:
            drops.append(f"{time.strftime('%H:%M:%S')} USB link lost")
            print(f"   !! USB link lost at {time.strftime('%H:%M:%S')}, reconnecting", flush=True)
            try:
                s.close()
            except Exception:
                pass
            time.sleep(1.5)
            s = open_port()
            buf = b""
            continue
        while b"\n" in buf:
            ln, buf = buf.split(b"\n", 1)
            ln = ln.decode(errors="replace").strip()
            if ln.startswith("@stat"):
                d = dict(re.findall(r"(\w+)=(\S+)", ln))
                if "up_s" in last and "up_s" in d and int(d["up_s"]) < int(last["up_s"]):
                    drops.append(f"{time.strftime('%H:%M:%S')} Teensy restarted (up_s {last['up_s']} -> {d['up_s']})")
                    print(f"   !! Teensy restarted (up_s {last['up_s']} -> {d['up_s']})", flush=True)
                    last.pop("i2c_err", None)
                if "i2c_err" in d:
                    new = [int(x) for x in d["i2c_err"].split(",")]
                    old = [int(x) for x in last["i2c_err"].split(",")] if "i2c_err" in last else new
                    for k in (0, 1):
                        errsum[k] += max(0, new[k] - old[k])
                last.update(d)
                out.append(("stat", d))
            elif ln.startswith(("@pod", "@reset", "@info", "#")):
                out.append(("ev", ln))
    return out


def send(c):
    s.write(c.encode()); s.flush()


def wait_all_ok(secs):
    t0 = time.time()
    while time.time() - t0 < secs:
        lines(0.2)
        if last.get("ok") == "111111":
            return time.time() - t0
    return None


lines(1.5)
send("#A0")                                  # no automatic resets: problems must show, not be hidden
send("i")
info = next((ln for k, ln in lines(1.0) if k == "ev" and ln.startswith("@info")), "")
print(f"=== I2C cable test {LABEL}  ({time.strftime('%Y-%m-%d %H:%M')})")
print("   ", re.search(r" pods=\S+", info).group(0) if " pods=" in info else info[:120])
if wait_all_ok(20) is None:
    print("   not all IMUs running at the start: ok =", last.get("ok"))

# ---- 1. streaming
print(f"\n1. streaming {SECS} s at 400 kHz")
e0 = list(errsum)
hz = {n: [] for n in NAMES}
okfrac = {n: 0 for n in NAMES}
maxloop = []
events = []
nstat = 0
shown = 0
t0 = time.time()
while time.time() - t0 < SECS:
    for k, v in lines(1.0):
        if k == "stat":
            nstat += 1
            for item in v["hz"].split(","):
                n, f = item.split(":")
                hz[n].append(float(f))
            for n, c in zip(NAMES, v["ok"]):
                okfrac[n] += c == "1"
            maxloop.append(int(v["maxloop"]))
        elif v.startswith(("@pod", "@reset")):
            events.append(f"{time.time() - t0:6.1f}s {v}")
    el = int(time.time() - t0)
    if el // 30 != shown:
        shown = el // 30
        print(f"   {el:4d} s  ok={last.get('ok')}  i2c_err={last.get('i2c_err')}", flush=True)
e1 = list(errsum)
print(f"   {'IMU':4} {'mean Hz':>8} {'min Hz':>7} {'running':>8}")
for n in NAMES:
    h = hz[n][1:] or [0]
    print(f"   {n:4} {statistics.mean(h):8.1f} {min(h):7.1f} {100 * okfrac[n] / max(nstat, 1):7.1f}%")
print(f"   I2C errors: bus A {e1[0] - e0[0]}, bus B {e1[1] - e0[1]}   (per minute: "
      f"{(e1[0] - e0[0]) * 60 / SECS:.2f}, {(e1[1] - e0[1]) * 60 / SECS:.2f})")
print(f"   loop time max {max(maxloop)} us, median of the per-second max {int(statistics.median(maxloop))} us")
print(f"   IMU state changes: {len(events)}")
for e in events[:20]:
    print("     " + e)

# ---- 2. start-up
print("\n2. start-up at 100 kHz: restart all IMUs, 5 times")
times = []
for r in range(5):
    send("r")
    lines(0.5)
    t = wait_all_ok(20)
    times.append(t)
    print(f"   round {r + 1}: " + (f"all six running after {t + 0.5:.1f} s" if t is not None else f"NOT all running after 20 s: ok={last.get('ok')}"))
    lines(2)

# ---- 3. recovery
print("\n3. bus recovery on each bus (expect clocks:0, sda-free)")
for b in "ab":
    send("#R" + b)
    ev = [v for k, v in lines(2.0) if k == "ev" and v.startswith("@reset")]
    print("   " + (ev[0] if ev else "no reply") + f"   ok={last.get('ok')}")

send("#A1")
print(f"\n   USB drops / Teensy restarts during the test: {len(drops)}")
for d in drops:
    print("     " + d)
ok = not drops and all(t is not None for t in times) and last.get("ok") == "111111"
print(f"\n=== {'PASS' if ok and e1[0] - e0[0] == 0 and e1[1] - e0[1] == 0 else 'CHECK'}: "
      f"I2C errors A {e1[0] - e0[0]} / B {e1[1] - e0[1]} in {SECS} s, start-up "
      f"{'all OK' if all(t is not None for t in times) else 'FAILED'}, final ok={last.get('ok')}")
s.close()
