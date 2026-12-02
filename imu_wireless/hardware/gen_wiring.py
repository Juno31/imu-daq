"""Generates wiring.html: pin-level wiring of the wireless IMU-only logger.

Teensy 4.1 + two Adafruit PCA9546A muxes + six Adafruit BNO085 (same as the second set, hardware/wiring/
teensy41_wiring_adafruit.html) + Seeed XIAO ESP32-S3 WiFi bridge on Serial2 + USB power bank. No DAQ, no EMG.
Firmware: firmware/teensy_imu_wifi (Teensy), firmware/esp32_wifi_bridge (XIAO).  Run:  python gen_wiring.py
"""
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "hardware" / "wiring"))
from gen_wiring import CSS, C, R, T, W, f, svg, teensy          # noqa: E402
from gen_wiring_adafruit import MUX_H, S, bno, mux, qw            # noqa: E402

OUT = pathlib.Path(__file__).with_name("wiring.html")

# XIAO ESP32-S3, top view, USB-C up. Pins as printed: left D0..D6, right 5V GND 3V3 D10 D9 D8 D7.
XL = ["D0", "D1", "D2", "D3", "D4", "D5", "D6"]
XR = ["5V", "GND", "3V3", "D10", "D9", "D8", "D7"]
XNOTE = {"D6": "TX", "D7": "RX"}


def xiao(x0, y0, used):
    """used: {pin name: colour key}. Returns (svg parts, {pin: xy})."""
    w, h, p = 150, 200, 24
    b = [R(x0, y0, w, h, "pcb", 8), R(x0 + 50, y0 - 12, 50, 26, "part", 4), T(x0 + 75, y0 + 5, "USB-C", "pin8", "middle"),
         R(x0 + 46, y0 + 70, 58, 50, "part", 3), T(x0 + 75, y0 + 92, "ESP32", "pin8", "middle"), T(x0 + 75, y0 + 104, "-S3", "pin8", "middle"),
         R(x0 + 60, y0 + h - 22, 30, 14, "part fa", 2), T(x0 + 75, y0 + h + 14, "U.FL antenna", "pin8", "middle")]
    pins = {}
    for col, names, x, side in ((0, XL, x0 + 14, "l"), (1, XR, x0 + w - 14, "r")):
        for i, n in enumerate(names):
            y = y0 + 34 + i * p
            c = used.get(n)
            b.append(C(x, y, 7 if c else 5, f"pad f{c}" if c else "pad"))
            lab = n + (f"/{XNOTE[n]}" if n in XNOTE else "")
            b.append(T(x + (12 if side == "l" else -12), y + 4, lab, f"pin b t{c}" if c else "pin", None if side == "l" else "end"))
            pins[n] = (x, y)
    return b, pins


def hop(x, y):
    """Small bridge where a wire crosses another one without a connection."""
    return f'<path class="hopbg" d="M{f(x - 7)} {f(y)} A7 7 0 0 1 {f(x + 7)} {f(y)}"/>'


def figure():
    b = []
    TX, TY = 300, 720
    # top row: VIN 0, GND 1, 3V3 2, 19 = idx 7, 18 = 8, 17 = 9, 16 = 10, GND 14 | bottom: GND 0, pin 7 = idx 8, pin 8 = idx 9, 3V3 14
    tb, P = teensy(TX, TY, {0: "5", 1: "g", 2: "3", 7: "c", 8: "d", 9: "d", 10: "c", 14: "g"},
                   {0: "g", 8: "t", 9: "e", 14: "3"}, "Teensy 4.1 · top view · microSD = recordings")
    b += tb
    p = lambda row, i: P(row, i)

    TOPY, MY, BOTY = 20, 250, 450

    def column(cx, name, sites, imu0):
        out = []
        mb, socks, inp = mux(cx + 200, MY, name, used=tuple(range(len(sites))))
        out += mb
        place = {3: (cx + 60, TOPY), 2: (cx + 330, TOPY), 0: (cx + 60, BOTY), 1: (cx + 330, BOTY)}
        chan = {3: cx + 35, 0: cx + 35, 2: cx + 305, 1: cx + 305}
        jog = {3: MY - 18, 2: MY - 10, 0: MY + MUX_H * S + 18, 1: MY + MUX_H * S + 10}
        for ch in range(len(sites)):
            px, py = place[ch]
            ib, s_in = bno(px, py, f"IMU{imu0 + ch} · {sites[ch]} · 0x4A")
            out += ib
            sx, sy = socks[ch]
            out.append(qw([(sx, sy), (sx, jog[ch]), (chan[ch], jog[ch]), (chan[ch], s_in[1]), s_in]))
            out.append(T(chan[ch] + 6, (jog[ch] + s_in[1]) / 2, f"ch{ch}", "pin8 q"))
        return out, inp

    cb, inB = column(20, "Mux B · Wire · 0x70", ["L3", "L5", "S2"], 4)
    ca, inA = column(640, "Mux A · Wire1 · 0x70", ["T1", "T7", "T12"], 1)
    b += cb + ca

    PY = 648

    def lead(px, cols, name, inp):
        out = [R(px - 6, PY, 42, 12, "plug", 2), T(px + 44, PY + 10, name, "lab")]
        for (x, y), cx, ty, c in cols:
            out.append(W([(x, y), (x, ty), (cx, ty), (cx, PY + 12)], f"w{c}"))
        out.append(qw([(px + 15, PY), (px + 15, inp[1]), inp]))
        return out

    b += lead(30, [(p("t", 1), 30, 702, "g"), (p("t", 2), 39, 692, "3"),
                   (p("t", 7), 48, 682, "c"), (p("t", 8), 57, 672, "d")], "lead B · STEMMA QT", inB)
    b += lead(640, [(p("t", 9), 640, 672, "d"), (p("t", 10), 649, 682, "c"),
                    (p("t", 14), 658, 692, "g")], "lead A · STEMMA QT", inA)
    vx, vy = p("b", 14)
    b.append(W([(vx, vy), (vx, 872), (960, 872), (960, 702), (667, 702), (667, PY + 12)], "w3"))
    b.append(T(966, 790, "3V3 (bottom row)", "pin8 b t3"))

    # ---------------- XIAO ESP32-S3 WiFi bridge
    XX, XY = 640, 930
    xb, X = xiao(XX, XY, {"D6": "t", "D7": "e", "5V": "5", "GND": "g"})
    b += xb
    b.append(T(XX + 75, XY + 238, "WiFi bridge · XIAO ESP32-S3 · UART1 1 Mbaud", "b", "middle"))
    rx2, tx2, gnd, vin = p("b", 8), p("b", 9), p("b", 0), p("t", 0)
    d6, d7, x5, xg = X["D6"], X["D7"], X["5V"], X["GND"]
    # pin 7 RX2 <- D6 TX
    b.append(W([rx2, (rx2[0], d6[1]), d6], "wt"))
    # pin 8 TX2 -> D7 RX, round the right side of the XIAO
    b.append(W([tx2, (tx2[0], 900), (900, 900), (900, d7[1]), d7], "we"))
    # GND and 5V come round below and enter from the right (they hop over the TX2 wire)
    b.append(W([gnd, (gnd[0], 1180), (860, 1180), (860, xg[1]), xg], "wg"))
    b.append(W([vin, (vin[0], 712), (262, 712), (262, 1195), (880, 1195), (880, x5[1]), x5], "w5"))
    b.append(T(258, 960, "VIN 5 V", "pin8 b t5", "end"))
    b.append(T(560, 1172, "GND", "pin8 b tg"))
    b.append(T(560, 1210, "5 V (VIN → XIAO 5V)", "pin8 b t5"))
    b.append(T(rx2[0] - 6, 1010, "RX2 ← TX", "pin8 b tt", "end"))
    b.append(T(906, 960, "TX2 → RX", "pin8 b te"))

    # ---------------- power bank + PC (wireless)
    PBX, PBY = 30, 860
    b.append(R(PBX, PBY, 170, 90, "part", 8))
    b.append(T(PBX + 85, PBY + 40, "USB power bank", "b", "middle"))
    b.append(T(PBX + 85, PBY + 58, "5 V, ≥ 1 A", "s", "middle"))
    b.append(f'<path class="cab" d="M{PBX + 170} {PBY + 30} H{TX - 30} V{TY + 64} H{TX - 14}"/>')
    b.append(T(PBX + 10, PBY - 10, "USB cable → Teensy USB", "pin8"))
    b.append(R(1010, 960, 190, 110, "part", 8))
    b.append(T(1105, 995, "PC · IMU Wireless GUI", "b", "middle"))
    b.append(T(1105, 1015, "TCP 3333 · UDP 3334", "pin8", "middle"))
    b.append(T(1105, 1033, "WiFi network, or the", "s", "middle"))
    b.append(T(1105, 1049, "bridge's own IMU-WIFI-xxxx", "s", "middle"))
    b.append('<path class="wx" style="fill:none;stroke-width:2.4" d="M820 1120 C 900 1120 940 1040 1010 1020"/>')
    b.append(T(915, 1110, "WiFi 2.4 GHz", "lab"))
    return svg(1230, 1230, "Pin-level wiring of the wireless IMU logger: Teensy 4.1, two Adafruit PCA9546A muxes, "
                           "six Adafruit BNO085, XIAO ESP32-S3 WiFi bridge and a USB power bank", b)


# ---------------------------------------------------------------- figure 2: reset wires (firmware 2.1)
def bno_rst(x0, y0, title):
    """BNO085 board (same as bno()), RST pad (top row) used. Returns (svg parts, RST pad xy)."""
    from gen_wiring_adafruit import BNO_H, BNO_TOP, BNO_BOT, HDR_X
    Y = lambda mm: y0 + (BNO_H - mm) * S
    X = lambda mm: x0 + mm * S
    b, _ = bno(x0, y0, title)
    rx, ry = X(HDR_X[BNO_TOP.index("RST")]), Y(20.32)
    b.append(C(rx, ry, 7, "pad fr"))
    b.append(T(rx, ry + 17, "RST", "pin b tr", "middle"))
    return b, (rx, ry)


def mux_rst(x0, y0, title):
    from gen_wiring_adafruit import MUX_H
    Y = lambda mm: y0 + (MUX_H - mm) * S
    b, _, _ = mux(x0, y0, title, used=(0, 1, 2))
    rx, ry = x0 + 22.86 * S, Y(15.24)
    b.append(C(rx, ry, 7, "pad fm"))
    b.append(T(rx - 10, ry + 4, "RST", "pin b tm", "end"))
    return b, (rx, ry)


def switch(x0, y0, title, lead):
    """P-MOSFET high-side switch (AO3401A, SOT-23 on an adapter): S left (3V3 in), G right, D bottom (out).
    Returns (svg parts, S xy, G xy)."""
    w, h = 180, 70
    b = [R(x0, y0, w, h, "pcb", 6), R(x0 + 70, y0 + 22, 40, 26, "part", 3), T(x0 + 90, y0 + 39, "Q", "pin8", "middle"),
         T(x0 + 90, y0 + 16, title, "b", "middle"), T(x0 + 125, y0 + 62, "AO3401A", "pin8", "middle")]
    sx, sy = x0, y0 + 35
    gx, gy = x0 + w, y0 + 35
    dx, dy = x0 + 40, y0 + h
    b += [C(sx, sy, 7, "pad f3"), T(sx + 12, sy + 4, "S", "pin b t3"),
          C(gx, gy, 7, "pad fq"), T(gx - 12, gy + 4, "G", "pin b tq", "end"),
          C(dx, dy, 7, "pad f3"), T(dx + 12, dy - 6, "D", "pin b t3")]
    # D -> the lead's red wire (switched 3V3 into the mux IN socket)
    b.append(W([(dx, dy), (dx, dy + 18), (dx + 18, dy + 18)], "w3"))
    b.append(R(dx + 18, dy + 12, 30, 12, "plug", 2))
    b.append(T(dx + 54, dy + 22, f"{lead} red", "pin8 b t3"))
    # gate: 1 k in series (drawn on the gate wire by the caller), 100 k to GND
    b.append(W([(gx + 8, gy), (gx + 8, gy + 22)], "wq"))
    b.append(R(gx + 2, gy + 22, 12, 22, "res", 2))
    b.append(T(gx + 18, gy + 37, "100 k", "pin8"))
    b.append(W([(gx + 8, gy + 44), (gx + 8, gy + 52)], "wg"))
    b.append(f'<path class="w wg" d="M{f(gx)} {f(gy + 52)} H{f(gx + 16)} M{f(gx + 3)} {f(gy + 56)} H{f(gx + 13)} M{f(gx + 6)} {f(gy + 60)} H{f(gx + 10)}"/>')
    b.append(T(gx + 20, gy + 60, "GND", "pin8"))
    return b, (sx, sy), (gx, gy)


def figure_reset():
    b = []
    TX, TY = 420, 700
    # top: 3V3 = idx 2, 23 = 3, 22 = 4, 21 = 5, 20 = 6 | bottom: 2 = idx 3, 3 = 4, 4 = 5, 5 = 6, 6 = 7, 9 = 10
    tb, P = teensy(TX, TY, {2: "3", 3: "q", 4: "q", 5: "m", 6: "m"},
                   {3: "r", 4: "r", 5: "r", 6: "r", 7: "r", 10: "r"}, "Teensy 4.1 · top view · reset wires")
    b += tb
    # IMUs: row 1 = bus B (L3 L5 S2), row 2 = bus A (T1 T7 T12), RST pads in the top header row
    R1, R2, XS = 90, 330, (90, 330, 570)
    rst = {}
    for (nm, ad), x in zip((("L3", "IMU4 · L3"), ("L5", "IMU5 · L5"), ("S2", "IMU6 · S2")), XS):
        ib, rst[nm] = bno_rst(x, R1, f"{ad} · Mux B ch{XS.index(x)}")
        b += ib
    for (nm, ad), x in zip((("T1", "IMU1 · T1"), ("T7", "IMU2 · T7"), ("T12", "IMU3 · T12")), XS):
        ib, rst[nm] = bno_rst(x, R2, f"{ad} · Mux A ch{XS.index(x)}")
        b += ib
    # IMU RST wires: up from the pad, left to the margin, down past the Teensy, right under it, up to the pin.
    # Nested so nothing crosses: the pin furthest right (9) runs outermost.
    wires = [("T1", 3, 322, 76, 840), ("T7", 4, 308, 66, 852), ("T12", 5, 294, 56, 864),
             ("L3", 6, 72, 42, 876), ("L5", 7, 58, 32, 888), ("S2", 10, 44, 22, 900)]
    pin_no = {3: "2", 4: "3", 5: "4", 6: "5", 7: "6", 10: "9"}
    for nm, idx, ly, mx, by in wires:
        (rx, ry), (px, py) = rst[nm], P("b", idx)
        b.append(W([(rx, ry), (rx, ly), (mx, ly), (mx, by), (px, by), (px, py)], "wr"))
        b.append(T(110, by - 3, f"pin {pin_no[idx]} → {nm} RST", "pin8 b tr"))

    # muxes (only the RST pad is new; the leads are as in figure 1) and the two power switches
    MXX = 880
    ma, mra = mux_rst(MXX, 40, "Mux A · Wire1 · 0x70")
    mb, mrb = mux_rst(MXX, 225, "Mux B · Wire · 0x70")
    b += ma + mb
    b.append(T(MXX - 8, 40 + 20, "IN ← lead A (figure 1)", "pin8", "end"))
    b.append(T(MXX - 8, 225 + 20, "IN ← lead B (figure 1)", "pin8", "end"))
    sa, sA, gA = switch(MXX, 420, "Power switch A", "lead A")
    sb, sB, gB = switch(MXX, 530, "Power switch B", "lead B")
    b += sa + sb
    # top-row wires: up from the pin, right along a lane, up the right side, left into the pad.
    # Leftmost pin -> highest lane -> leftmost riser -> lowest target.
    v3 = P("t", 2)
    b.append(W([v3, (v3[0], 636), (800, 636), (800, sA[1]), sA], "w3"))
    b.append(W([(800, sB[1]), sB], "w3"))
    b.append(C(800, sB[1], 4, "f3"))
    b.append(T(806, 630, "3V3 → both switches (S)", "pin8 b t3"))
    for idx, lane, riser, (tx, ty), cls, lab in (
            (3, 648, 1120, gB, "wq", "23 → G B"), (4, 660, 1140, gA, "wq", "22 → G A"),
            (5, 672, 1160, mrb, "wm", "21 → Mux B RST"), (6, 684, 1180, mra, "wm", "20 → Mux A RST")):
        px, py = P("t", idx)
        b.append(W([(px, py), (px, lane), (riser, lane), (riser, ty), (tx, ty)], cls))
        b.append(T(riser - 4, lane - 3, lab, f"pin8 b t{cls[1]}", "end"))
    for g in (gA, gB):                                     # 1 k series resistor on each gate wire
        b.append(R(g[0] + 22, g[1] - 6, 26, 12, "res", 2))
        b.append(T(g[0] + 35, g[1] - 10, "1 k", "pin8", "middle"))
    return svg(1230, 930, "Reset wires of the wireless IMU logger: BNO085 RST pads, mux RST pads and two P-MOSFET bus power "
                          "switches to Teensy 4.1 pins", b)


LEGEND2 = ('<div class="legend"><span><i style="border-color:var(--wr)"></i>IMU RST (pins 2 3 4 · 5 6 9)</span>'
           '<span><i style="border-color:var(--wm)"></i>Mux RST (pins 20 21)</span>'
           '<span><i style="border-color:var(--wq)"></i>power switch gate (pins 22 23)</span>'
           '<span><i style="border-color:var(--w3)"></i>3.3 V</span><span><i style="border-color:var(--wg)"></i>GND</span></div>')

LEGEND = ('<div class="legend"><span><i style="border-color:var(--w5)"></i>5 V</span><span><i style="border-color:var(--w3)"></i>3.3 V</span>'
          '<span><i style="border-color:var(--wg)"></i>GND</span><span><i style="border-color:var(--wd)"></i>SDA</span>'
          '<span><i style="border-color:var(--wc)"></i>SCL</span><span><i style="border-color:var(--we)"></i>TX2 → XIAO RX</span>'
          '<span><i style="border-color:var(--wt)"></i>XIAO TX → RX2</span>'
          '<span><i style="border-color:var(--accent);border-top-width:5px"></i>STEMMA QT / Qwiic cable</span>'
          '<span><i style="border-color:var(--muted);border-top-width:6px"></i>USB cable</span></div>')

PARTS = """<h2>Parts</h2><table class="parts">
<tr><th>Part</th><th>Qty</th><th>Role · address</th></tr>
<tr><td>Teensy 4.1 (with microSD card, exFAT)</td><td>1</td><td>logger: reads the IMUs at 120 Hz, writes TRIALnnn.CSV, streams to Serial2</td></tr>
<tr><td>Adafruit PCA9546A STEMMA QT mux (5664)</td><td>2</td><td>Mux A on Wire1 (16/17), Mux B on Wire (19/18), both 0x70</td></tr>
<tr><td>Adafruit BNO085 (4754)</td><td>6</td><td>IMU1–3 T1 T7 T12 on Mux A ch0–2 · IMU4–6 L3 L5 S2 on Mux B ch0–2 · all 0x4A</td></tr>
<tr><td>STEMMA QT / Qwiic cables</td><td>6 + 2</td><td>mux → IMU; 2 leads Qwiic-to-female-jumper (Teensy → mux IN)</td></tr>
<tr><td>Seeed XIAO ESP32-S3 (+ U.FL antenna)</td><td>1</td><td>WiFi bridge: Teensy Serial2 ⇄ TCP 3333</td></tr>
<tr><td>Jumper wires</td><td>4</td><td>Teensy 8 → D7, Teensy 7 ← D6, VIN → 5V, GND → GND</td></tr>
<tr><td>USB power bank (5 V, ≥ 1 A, no auto-off at low load)</td><td>1</td><td>powers the Teensy over USB; the XIAO takes 5 V from VIN</td></tr>
<tr><td>AO3401A P-MOSFET (SOT-23, on a SOT-23 adapter)</td><td>2</td><td>bus power switches A / B: S = Teensy 3V3, D = the lead's red wire, G = pin 22 / 23</td></tr>
<tr><td>Resistors 1 kΩ / 100 kΩ</td><td>2 + 2</td><td>1 k in series with each gate, 100 k gate → GND (on by default)</td></tr>
<tr><td>Thin wires (e.g. 30 AWG)</td><td>10</td><td>BNO085 RST × 6 (pins 2 3 4 5 6 9), mux RST × 2 (20 21), gates × 2 (22 23)</td></tr>
</table>"""

page = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Wireless IMU logger wiring · pin level</title><style>{CSS}
.hopbg {{ fill:none; stroke:var(--surface); stroke-width:6; }}
svg text.tr {{ fill:var(--wr); }} svg text.tm {{ fill:var(--wm); }} svg text.tq {{ fill:var(--wq); }}
.wr {{ stroke:var(--wr); }} .wm {{ stroke:var(--wm); }} .wq {{ stroke:var(--wq); }}
.pad.fr {{ fill:var(--wr); }} .pad.fm {{ fill:var(--wm); }} .pad.fq {{ fill:var(--wq); }}
:root {{ --wr:#c2378b; --wm:#8a5a2b; --wq:#5f8a1d; }}
@media (prefers-color-scheme: dark) {{ :root {{ --wr:#ec6fb8; --wm:#c99560; --wq:#9ccc4f; }} }}
table.parts {{ border-collapse:collapse; font-size:13px; }} table.parts td, table.parts th {{ border-bottom:1px solid var(--line); padding:4px 10px; text-align:left; }}
</style></head><body><main>
<h1>Wireless IMU logger · Teensy 4.1 + 6 × BNO085 + XIAO ESP32-S3 · pin level</h1>
<p>Mux A (Wire1) ch0–2 = T1 T7 T12, Mux B (Wire) ch0–2 = L3 L5 S2, ch3 free. Teensy Serial2 (pin 7 RX2, pin 8 TX2) ⇄ XIAO UART (D6 TX, D7 RX) at 1 Mbaud.
Firmware: <code>firmware/teensy_imu_wifi</code>, <code>firmware/esp32_wifi_bridge</code>.</p>
{LEGEND}
<div class="dia">{figure()}</div>
<p>Power bank → Teensy USB. XIAO powered from Teensy VIN (5 V) into its 5V pin, not from 3V3 (WiFi peaks ~350 mA). All signal pins are 3.3 V; never put 5 V on a Teensy pin or on a Qwiic red wire.</p>
<h2>Reset wires (firmware 2.1)</h2>
<p>Every reset in the GUI's <b>Hardware reset</b> card. The I2C bus recovery (9 SCL clocks + STOP) needs no wire. Without these wires the
firmware still runs; set a pin to −1 in <code>teensy_imu_wifi.ino</code> (IMU_RST, MUX_RST, BUS_PWR) for a wire you leave out.</p>
{LEGEND2}
<div class="dia">{figure_reset()}</div>
<p>Each power switch sits in the red (3V3) wire of its lead: cut the red wire of lead A / B and put the switch in it (S to the Teensy 3V3 side,
D to the mux side). The 100 k pull-down keeps the bus on while the Teensy starts; pin high = off. Reset pads are 3.3 V logic, active low.</p>
{PARTS}
</main></body></html>
"""

if __name__ == "__main__":
    OUT.write_text(page, encoding="utf-8")
    print("wrote", OUT, len(page))
