"""Generates teensy41_wiring_adafruit.html: pin-level wiring of the second set. It is the same Teensy 4.1 brace
wiring as teensy41_wiring.html, but with Adafruit PCA9546A STEMMA QT muxes (product 5664) and Adafruit BNO085
IMUs (product 4754) at their default 0x4A. Six IMUs: Mux A ch0-2 = T1 T7 T12, Mux B ch0-2 = L3 L5 S2, ch3 free.
Firmware: firmware/teensy_spine_imu (six pods; probes 0x4B, then 0x4A).

Board geometry and silkscreen labels come from the Adafruit Eagle files (8 px per mm):
  BNO085:   hardware/dimension/adafruit_bno085/Adafruit_BNO08x.brd. 25.4 x 22.86 mm. Bottom header VIN 3Vo GND SCL
            SDA INT, top header BT P0 P1 RST DI CS, STEMMA QT sockets on the left and right edges at y 11.43.
  PCA9546A: github.com/adafruit/Adafruit-PCA9546-PCB, "PCA9546 STEMMA QT.brd". 25.4 x 20.32 mm. Input socket on the
            left edge, ch0/ch1 sockets on the bottom edge, ch3/ch2 on the top edge, right header V+ - SCL SDA RST.
EMG is unchanged: see emg_wiring.html.  Run:  python gen_wiring_adafruit.py
"""
import pathlib

from gen_wiring import CSS, C, R, T, W, f, svg, teensy

OUT = pathlib.Path(__file__).with_name("teensy41_wiring_adafruit.html")
S = 8  # px per mm


# ------------------------------------------------------------------ Adafruit BNO085 (4754), top view
BNO_W, BNO_H = 25.4, 22.86
BNO_BOT = ["VIN", "3Vo", "GND", "SCL", "SDA", "INT"]   # y 2.54 mm
BNO_TOP = ["BT", "P0", "P1", "RST", "DI", "CS"]        # y 20.32 mm
HDR_X = [6.35, 8.89, 11.43, 13.97, 16.51, 19.05]


def bno(x0, y0, title):
    """Returns (svg parts, left STEMMA QT socket outer point)."""
    Y = lambda mm: y0 + (BNO_H - mm) * S
    X = lambda mm: x0 + mm * S
    b = [R(x0, y0, BNO_W * S, BNO_H * S, "pcb", 14)]
    for names, ymm, below in ((BNO_TOP, 20.32, True), (BNO_BOT, 2.54, False)):
        for n, xmm in zip(names, HDR_X):
            b.append(C(X(xmm), Y(ymm), 5, "pad"))
            b.append(T(X(xmm), Y(ymm) + (17 if below else -10), n, "pin", "middle"))
    # STEMMA QT sockets: left (used) and right (free, could chain)
    b.append(R(x0 - 2, Y(11.43) - 24, 4.5 * S, 48, "part fa", 2))
    b.append(R(X(BNO_W) - 4.5 * S + 2, Y(11.43) - 24, 4.5 * S, 48, "part", 2))
    b.append(T(X(12.7), Y(11.43) - 4, title, "b", "middle"))
    b.append(T(X(12.7), Y(11.43) + 12, "BNO085 · DI open", "pin8", "middle"))
    return b, (x0 - 2, Y(11.43))


# ------------------------------------------------------------------ Adafruit PCA9546A STEMMA QT (5664), top view
MUX_W, MUX_H = 25.4, 20.32
MUX_HDR = [("V+", 5.08), ("−", 7.62), ("SCL", 10.16), ("SDA", 12.70), ("RST", 15.24)]   # x 22.86 mm, as printed
MUX_SOCK = {0: (8.89, "b"), 1: (16.51, "b"), 3: (8.89, "t"), 2: (16.51, "t")}          # channel: (x mm, edge)


def mux(x0, y0, title, used=(0, 1, 2, 3)):
    """Returns (svg parts, {ch: socket outer point}, input socket outer point)."""
    Y = lambda mm: y0 + (MUX_H - mm) * S
    X = lambda mm: x0 + mm * S
    b = [R(x0, y0, MUX_W * S, MUX_H * S, "pcb", 6)]
    for n, ymm in MUX_HDR:
        b.append(C(X(22.86), Y(ymm), 5, "pad"))
        b.append(T(X(22.86) - 10, Y(ymm) + 4, n, "pin", "end"))
    socks = {}
    for ch, (xmm, edge) in MUX_SOCK.items():
        yy = y0 - 2 if edge == "t" else y0 + MUX_H * S - 4.5 * S + 2
        b.append(R(X(xmm) - 24, yy, 48, 4.5 * S, "part fa" if ch in used else "part", 2))
        b.append(T(X(xmm), yy + (52 if edge == "t" else -8), str(ch) if ch in used else f"{ch} free",
                   "pin b" if ch in used else "pin8", "middle"))
        socks[ch] = (X(xmm), y0 - 2 if edge == "t" else y0 + MUX_H * S + 2)
    b.append(R(x0 - 2, Y(10.16) - 24, 4.5 * S, 48, "part fa", 2))
    b.append(T(x0 + 16, Y(10.16) - 30, "IN", "pin b", "middle"))
    b.append(T(X(11.3), Y(10.16) - 2, title, "b", "middle"))
    b.append(T(X(11.3), Y(10.16) + 14, "0x70 · PCA9546A", "pin8", "middle"))
    b.append(T(X(11.3), Y(10.16) + 27, "A0–A2 open", "pin8", "middle"))
    return b, socks, (x0 - 2, Y(10.16))


def qw(pts):
    d = "M" + " L".join(f"{f(x)} {f(y)}" for x, y in pts)
    return f'<path class="qw" d="{d}"/>'


# ------------------------------------------------------------------ figure
def figure():
    b = []
    TX, TY = 300, 720
    tb, P = teensy(TX, TY, {1: "g", 2: "3", 7: "c", 8: "d", 9: "d", 10: "c", 14: "g"},
                   {0: "g", 2: "t", 3: "s", 14: "3"}, "Teensy 4.1 · top view")
    b += tb
    p = lambda row, i: P(row, i)

    TOPY, MY, BOTY = 20, 250, 450      # IMU row above, muxes, IMU row below
    LEAD_Y = 331                       # = mux input socket centre (MY + (20.32 - 10.16) * S)

    def column(cx, name, sites, imu0):
        """One mux with its 3 IMUs: ch2 above, ch0/ch1 below (where the sockets are); ch3 stays free."""
        out = []
        mb, socks, inp = mux(cx + 200, MY, name, used=tuple(range(len(sites))))
        out += mb
        place = {3: (cx + 60, TOPY), 2: (cx + 330, TOPY), 0: (cx + 60, BOTY), 1: (cx + 330, BOTY)}
        chan = {3: cx + 35, 0: cx + 35, 2: cx + 305, 1: cx + 305}        # cable channels left of each IMU
        jog = {3: MY - 18, 2: MY - 10, 0: MY + MUX_H * S + 18, 1: MY + MUX_H * S + 10}
        for ch in range(len(sites)):
            px, py = place[ch]
            ib, s_in = bno(px, py, f"IMU{imu0 + ch} · {sites[ch]} · 0x4A")
            out += ib
            sx, sy = socks[ch]
            out.append(qw([(sx, sy), (sx, jog[ch]), (chan[ch], jog[ch]), (chan[ch], s_in[1]), s_in]))
            out.append(T(chan[ch] + 6, (jog[ch] + s_in[1]) / 2, f"ch{ch}", "pin8 q"))
        return out, inp

    cb, inB = column(20, "Mux B · Wire", ["L3", "L5", "S2"], 4)
    b += cb
    ca, inA = column(640, "Mux A · Wire1", ["T1", "T7", "T12"], 1)
    b += ca

    # ---------------- STEMMA QT / Qwiic-to-jumper leads: Teensy pins -> plug -> cable -> mux IN
    PY = 648

    def lead(px, cols, name, inp, side):
        # cols: [(pin_xy, column_x, turn_y, colour)]
        out = [R(px - 6, PY, 42, 12, "plug", 2)]
        out.append(T(px - 12 if side == "l" else px + 44, PY + 10, name, "lab", "end" if side == "l" else None))
        for (x, y), cx, ty, c in cols:
            out.append(W([(x, y), (x, ty), (cx, ty), (cx, PY + 12)], f"w{c}"))
        out.append(qw([(px + 15, PY), (px + 15, inp[1]), inp]))
        return out

    # lead B (Wire): pins further right turn higher -> no crossings
    b += lead(30, [(p("t", 1), 30, 702, "g"), (p("t", 2), 39, 692, "3"),
                   (p("t", 7), 48, 682, "c"), (p("t", 8), 57, 672, "d")], "lead B", inB, "r")
    # lead A (Wire1): SDA1 17, SCL1 16, GND (top), 3V3 (bottom row, round the right end of the Teensy)
    vx, vy = p("b", 14)
    b += lead(640, [(p("t", 9), 640, 672, "d"), (p("t", 10), 649, 682, "c"),
                    (p("t", 14), 658, 692, "g")], "lead A", inA, "r")
    b.append(W([(vx, vy), (vx, 872), (920, 872), (920, 702), (667, 702), (667, PY + 12)], "w3"))
    b.append(T(926, 790, "3V3 (bottom row)", "pin8 b t3"))

    # ---------------- DAQ (same three wires as the senior's brace)
    DX, DY = 150, 900
    b.append(R(DX, DY, 560, 74, "daq", 6))
    b.append(T(DX + 380, DY + 40, "NI USB-6363 · screw terminals", "b", "middle"))

    def term(x, y, num, label, cls):
        return [R(x - 11, y - 9, 22, 18, "lever", 2), C(x, y, 4.5, "screw"),
                T(x, y + 26, num, f"pin b {cls}", "middle"), T(x, y + 38, label, "pin8", "middle")]

    ty = DY + 10
    for pin, tx, jy, num, lab, c in ((p("b", 0), 200, 856, "82", "D GND", "g"),
                                     (p("b", 2), 270, 868, "65", "P0.0", "t"),
                                     (p("b", 3), 340, 880, "59", "AI31", "s")):
        b += term(tx, ty, num, lab, f"t{c}")
        b.append(W([pin, (pin[0], jy), (tx, jy), (tx, ty - 9)], f"w{c}"))
    return svg(1220, 990, "Pin-level wiring of the second set: Teensy 4.1, two Adafruit PCA9546A muxes, "
                          "six Adafruit BNO085 and the NI USB-6363", b)


LEGEND = ('<div class="legend"><span><i style="border-color:var(--w3)"></i>3.3 V</span>'
          '<span><i style="border-color:var(--wg)"></i>GND</span><span><i style="border-color:var(--wd)"></i>SDA</span>'
          '<span><i style="border-color:var(--wc)"></i>SCL</span><span><i style="border-color:var(--wt)"></i>IMU data (TX1 → P0.0)</span>'
          '<span><i style="border-color:var(--ws)"></i>SYNC</span>'
          '<span><i style="border-color:var(--accent);border-top-width:5px"></i>STEMMA QT / Qwiic cable</span></div>')

page = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Second set wiring · Adafruit PCA9546A + BNO085</title><style>{CSS}</style></head><body><main>
<h1>Second set wiring · Adafruit PCA9546A + BNO085 · pin level</h1>
<p>Six IMUs, same Teensy pins as the senior's brace. Mux A ch0–2 = T1 T7 T12, Mux B ch0–2 = L3 L5 S2, ch3 free. Firmware <code>firmware/teensy_spine_imu</code> finds the BNO085 at 0x4A.</p>
{LEGEND}
<div class="dia">{figure()}</div>
<p>Teensy on USB to the PC. Everything on 3V3, never 5 V. EMG wiring unchanged: <a href="emg_wiring.html">emg_wiring.html</a>.</p>
</main></body></html>
"""

if __name__ == "__main__":
    OUT.write_text(page, encoding="utf-8")
    print("wrote", OUT, len(page))
