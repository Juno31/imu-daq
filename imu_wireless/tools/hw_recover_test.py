"""Bus recovery test on the real Teensy over USB: python tools/hw_recover_test.py COM5 (close the GUI and serial monitors first).
Uses the #J test command to leave each IMU and each mux stuck mid-byte, then checks #R, automatic and boot recovery."""
import re, sys, time
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM5"
NAMES = ["T1", "T7", "T12", "L3", "L5", "S2"]
s = None


def open_port(wait=15):
    global s
    t0 = time.time()
    while time.time() - t0 < wait:
        try:
            s = serial.Serial(PORT, 115200, timeout=0.05)
            return True
        except serial.SerialException:
            time.sleep(0.3)
    return False


class Reader:
    def __init__(self):
        self.buf = b""
        self.ok = None
        self.err = None
        self.hz = None

    def lines(self, secs):
        out = []
        t0 = time.time()
        while time.time() - t0 < secs:
            try:
                self.buf += s.read(4096)
            except serial.SerialException:
                break
            while b"\n" in self.buf:
                ln, self.buf = self.buf.split(b"\n", 1)
                ln = ln.decode(errors="replace").strip()
                if ln.startswith("@stat"):
                    m = re.search(r" ok=(\d+)", ln); self.ok = m and m.group(1)
                    m = re.search(r" i2c_err=(\S+)", ln); self.err = m and m.group(1)
                    m = re.search(r" hz=(\S+)", ln); self.hz = m and m.group(1)
                    out.append(("stat", ln))
                elif ln.startswith(("@reset", "@jam", "@pod", "@info", "# bus")):
                    out.append(("ev", ln))
        return out


R = Reader()


def send(cmd):
    s.write(cmd.encode())
    s.flush()


def show(evs, prefix="    "):
    for k, ln in evs:
        if k == "ev":
            print(prefix + ln)


def wait_ok(want="111111", secs=12):
    t0 = time.time()
    evs = []
    while time.time() - t0 < secs:
        evs += R.lines(0.25)
        if R.ok == want:
            return round(time.time() - t0, 1), evs
    return None, evs


assert open_port(), "no COM port"
R.lines(1.5)
send("#A0")                                              # automatic resets off for the manual part
show(R.lines(0.5))
t, _ = wait_ok(secs=15)
print(f"start: ok={R.ok} i2c_err={R.err}  hz={R.hz}")

print("\n== 1. recovery on a healthy bus (expect 0 clocks, sda-free, IMUs keep running)")
for b in "ab":
    lost = 0
    e0 = R.err
    for n in range(5):
        send("#R" + b)
        evs = R.lines(1.5)
        lost += sum(1 for k, ln in evs if ln.startswith("@pod") and "state=lost" in ln)
        recs = [ln.split("why=")[1] for k, ln in evs if ln.startswith("@reset what=bus")]
    print(f"    bus {b.upper()}: 5 recoveries, last {recs}, IMUs lost: {lost}, i2c_err {e0} -> {R.err}, ok={R.ok}")

print("\n== 2. stick each chip, check the bus stays down, then #R (automatic resets off)")
results = []
for tgt in ["0", "1", "2", "3", "4", "5", "a", "b"] * 3:
    name = NAMES[int(tgt)] if tgt.isdigit() else "Mux " + tgt.upper()
    bus = ("a" if int(tgt) < 3 else "b") if tgt.isdigit() else tgt
    wait_ok(secs=12)
    err0 = R.err
    send("#J" + tgt)
    evs = R.lines(3.2)                                     # 3 stat lines while stuck
    jam = next((ln for k, ln in evs if ln.startswith("@jam")), "?")
    down = R.ok
    send("#R" + bus)
    evs2 = R.lines(0.4)
    rec = next((ln for k, ln in evs2 if ln.startswith("@reset what=bus")), "?")
    t, evs3 = wait_ok(secs=12)
    print(f"  {name:6} {jam}")
    print(f"         ok while stuck (3 s) = {down}   i2c_err {err0} -> {R.err}")
    print(f"         {rec}")
    print(f"         all six OK again after {t} s" if t is not None else f"         NOT back after 12 s: ok={R.ok}")
    results.append((name, jam, down, rec, t))

print("\n  summary per target (3 rounds): stuck?, ok while stuck, result, clocks, seconds until all six OK")
agg = {}
for name, jam, down, rec, t in results:
    ev = rec.split("event=")[1].split()[0] if "event=" in rec else "?"
    why = rec.split("why=")[1] if "why=" in rec else "?"
    agg.setdefault(name, []).append(f"{int('held=1' in jam)} {down} {ev} {why} {t}s")
for name, rows in agg.items():
    print(f"    {name:6} " + " | ".join(rows))

print("\n== 3. automatic recovery (#A1): stick T7 and Mux B, do nothing")
send("#A1")
R.lines(0.5)
for tgt, bus in (("1", "A"), ("b", "B")):
    wait_ok(secs=12)
    send("#J" + tgt)
    t0 = time.time()
    got = None
    evs = []
    while time.time() - t0 < 15:
        e = R.lines(0.25)
        evs += e
        if any("@reset what=bus" in ln and "by=auto" in ln for k, ln in e):
            got = round(time.time() - t0, 1)
            break
    show([x for x in evs if x[1].startswith(("@jam", "@reset"))])
    t, _ = wait_ok(secs=12)
    print(f"    auto recovery after {got} s, all six OK {t} s later (ok={R.ok})")

print("\n== 4. boot recovery: stick bus A (T12), then reboot the Teensy (#T)")
for tgt in ("2", "b"):
    wait_ok(secs=12)
    send("#J" + tgt)
    show(R.lines(0.3))
    send("#T")
    R.lines(0.3)
    s.close()
    time.sleep(2.0)
    if not open_port(20):
        print("    port did not come back"); break
    R.buf = b""
    R.lines(1.0)
    send("i")
    evs = R.lines(1.0)
    info = next((ln for k, ln in evs if ln.startswith("@info")), "?")
    print("    " + (re.search(r"boot_bus=\S+", info).group(0) if "boot_bus" in info else info))
    t, _ = wait_ok(secs=15)
    print(f"    all six OK {t} s after the port came back (ok={R.ok})")

print(f"\nend: ok={R.ok} i2c_err={R.err} hz={R.hz}")
send("#A1")
s.close()
