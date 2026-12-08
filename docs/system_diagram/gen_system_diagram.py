#!/usr/bin/env python3
"""Overall system diagram of the wireless spine IMU system, in the style of the IMU Wireless GUI's wiring view
(imu_wireless/host/static/connections.js + connections.css, dark theme). The body-module part keeps that view's
geometry; PC details, the ESP-NOW dongle, the GoPro cameras and the Trigno sensors are added around it.
   python3 gen_system_diagram.py out.svg
Facts: Juno31/imu-daq main b8993de (README, firmware headers, host/link.py, gopro.py, delsys.py)."""
import sys
from xml.sax.saxutils import escape

W, H = 1600, 970
DX, DY = 300, 120                                   # offset of the GUI drawing's coordinates
K = dict(bg="#1c1c1c", surface="#1c1c1c", surface2="#232323", border="#404040", text="#ececeb", text2="#adaba8",
         text3="#8f8d8a", ok="#4bc37f", board="#17261d", boardline="#3f6b4f", warn="#facc15",
         v33="#e03131", gnd="#e6e9ef", sda="#1c7ed6", scl="#e0b000", v5="#e8590c", tx="#2f9e44", rx="#0b9e8e",
         wifi="#3867d6", qwiic="#aab2c0", usb="#9aa3b2")
SANS = "Inter, 'Segoe UI', Arial, Helvetica, sans-serif"
MONO = "'DejaVu Sans Mono', Consolas, Menlo, monospace"
wires, parts, pins, notes = [], [], [], []

def P(pts): return "M" + "L".join(f"{x},{y}" for x, y in pts)
def link(sig, pts, cable=False, dash=False):
    wires.append(f'<path d="{P(pts)}" fill="none" stroke="{K["text3"]}" stroke-width="{15 if cable else 11}" opacity=".18" '
                 f'stroke-linejoin="round" stroke-linecap="round"/>')
    wires.append(f'<path d="{P(pts)}" fill="none" stroke="{K[sig]}" stroke-width="{6 if cable else 2.4}" stroke-linejoin="round" '
                 f'stroke-linecap="round"{" stroke-dasharray=\"5 4\"" if dash else ""}/>')
def box(x, y, w, h, kind="", rx=7, to=None):
    fill, stroke, sw, d = K["surface"], K["border"], 1.5, ""
    if kind == "board": fill, stroke = K["board"], K["boardline"]
    if kind == "pc": stroke, sw = K["ok"], 2.2
    if kind == "note": stroke, d = K["text3"], ' stroke-dasharray="5 4"'
    (parts if to is None else to).append(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="{rx}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"{d}/>')
def txt(x, y, s, cls="s", a="start", to=None):
    f = {"t": (SANS, 12.5, 700, K["text"]), "s": (SANS, 10, 400, K["text2"]), "pl": (MONO, 9.5, 400, K["text3"]),
         "plb": (MONO, 9.5, 700, K["text"]), "h": (SANS, 20, 700, K["text"]), "sb": (SANS, 10, 700, K["text"])}[cls]
    (parts if to is None else to).append(f'<text x="{x}" y="{y}" font-family="{f[0]}" font-size="{f[1]}" font-weight="{f[2]}" '
                                         f'fill="{f[3]}" text-anchor="{a}">{escape(s)}</text>')
def term(x, y, sig):
    pins.append(f'<rect x="{x - 5}" y="{y - 5}" width="10" height="10" rx="2" fill="{K[sig]}" stroke="{K["text"]}" stroke-width=".8"/>')

# ---------------- title ----------------
txt(40, 40, "Wireless spine IMU system · overall wiring", "h")
# ---------------- PC ----------------
box(40, 60, 710, 90, "pc")
txt(56, 84, "PC · IMU Wireless GUI (Windows)", "t")
txt(56, 102, "browser GUI at http://127.0.0.1:8766  ↔  host/server.py (HTTP + live stream) · writes data/<session>/<trial>/", "s")
txt(56, 118, "Trigno Control Utility 3.5.9 (Trigno SDK server): TCP 50040 commands · 50043 EMG · 50044 AUX, started by the GUI", "s")
txt(56, 134, "speakers: start / stop beep of every recording, logged in events.csv", "s")

# ---------------- body module: the GUI's own drawing, shifted ----------------
LEFT = ["GND", "0", "1", "2", "3", "4", "5", "6", "7", "8", "9", "10", "11", "12", "3V3", "24", "25", "26", "27", "28", "29", "30", "31", "32"]
RIGHT = ["VIN", "GND", "3V3", "23", "22", "21", "20", "19", "18", "17", "16", "15", "14", "13", "GND", "41", "40", "39", "38", "37", "36", "35", "34", "33"]
USED = {"L0": "gnd", "L8": "rx", "L9": "tx", "L14": "v33", "R0": "v5", "R1": "gnd", "R2": "v33", "R7": "scl", "R8": "sda",
        "R9": "sda", "R10": "scl", "R14": "gnd"}
OPT = {"L3", "L4", "L5", "L6", "L7", "L10", "R3", "R4", "R5", "R6"}      # reset / power-switch pins of firmware 2.6
LX, RX = 566 + DX, 654 + DX
py = lambda i: 150 + DY + i * 21
XB = (250 + DX, 440 + DX, 108 + DY, 372 + DY)
MX, IX = (760 + DX, 880 + DX), (960 + DX, 1228 + DX)
o = lambda pts: [(x + DX, y + DY) for x, y in pts]

box(XB[0], XB[2], XB[1] - XB[0], XB[3] - XB[2], "board")
txt(335 + DX, 200 + DY, "XIAO ESP32-S3", "t", "middle")
txt(335 + DX, 215 + DY, "radio bridge · UART1", "s", "middle")
txt(335 + DX, 229 + DY, "esp32_wifi_bridge 1.2", "s", "middle")
txt(335 + DX, 243 + DY, "WiFi + ESP-NOW", "s", "middle")
parts.append(f'<rect x="{XB[0] - 12}" y="{230 + DY}" width="16" height="40" rx="3" fill="{K["surface2"]}" stroke="{K["usb"]}" stroke-width="1.5"/>')
txt(XB[0] + 10, 290 + DY, "USB-C (upload only)", "s")
for y, name, sig in [(128, "5V", "v5"), (150, "GND", "gnd"), (318, "D6 · TX", "rx"), (339, "D7 · RX", "tx")]:
    term(XB[1], y + DY, sig); txt(XB[1] - 12, y + DY + 3.5, name, "plb", "end")

box(560 + DX, 58 + DY, 100, 26); txt(610 + DX, 75 + DY, "power bank", "s", "middle")
link("usb", o([(610, 98), (610, 84)]), cable=True)
box(550 + DX, 112 + DY, 120, 548, "board")
parts.append(f'<rect x="{592 + DX}" y="{98 + DY}" width="36" height="18" rx="3" fill="{K["surface2"]}" stroke="{K["usb"]}" stroke-width="1.5"/>')
txt(610 + DX, 138 + DY, "Teensy 4.1", "t", "middle")
for side, names, x in (("L", LEFT, LX), ("R", RIGHT, RX)):
    for i, n in enumerate(names):
        u, k = USED.get(f"{side}{i}"), f"{side}{i}"
        if u: pins.append(f'<circle cx="{x}" cy="{py(i)}" r="5" fill="{K[u]}" stroke="{K["text"]}" stroke-width="1"/>')
        elif k in OPT: pins.append(f'<circle cx="{x}" cy="{py(i)}" r="5" fill="{K["surface"]}" stroke="{K["warn"]}" stroke-width="1.4" stroke-dasharray="2.2 2"/>')
        else: pins.append(f'<circle cx="{x}" cy="{py(i)}" r="5" fill="{K["surface"]}" stroke="{K["text3"]}" stroke-width="1.2"/>')
        txt(x + 10 if side == "L" else x - 10, py(i) + 3.5, n, "plb" if u else "pl", "start" if side == "L" else "end", pins)
box(575 + DX, 646 + DY, 70, 30); txt(610 + DX, 665 + DY, "microSD", "s", "middle")

link("v5", o([(654, 150), (684, 150), (684, 40), (470, 40), (470, 128), (440, 128)]))
txt(690 + DX, 60 + DY, "VIN → 5V", "s", to=wires)
txt(690 + DX, 74 + DY, "Teensy micro-USB: power bank,", "s", to=wires)
txt(690 + DX, 87 + DY, "or a USB cable to the PC (wired link, upload)", "s", to=wires)
link("gnd", o([(566, 150), (440, 150)]))
link("rx", o([(440, 318), (566, 318)]))
link("tx", o([(566, 339), (440, 339)]))
txt(452 + DX, 311 + DY, "D6 → pin 7 (RX2)", "s", to=wires)
txt(452 + DX, 354 + DY, "pin 8 (TX2) → D7", "s", to=wires)
txt(452 + DX, 367 + DY, "Serial2 · 1 Mbaud", "s", to=wires)
p = lambda i: 150 + i * 21
link("gnd", o([(654, p(1)), (720, p(1)), (720, 236), (760, 236)]))
link("v33", o([(654, p(2)), (700, p(2)), (700, 256), (760, 256)]))
link("scl", o([(654, p(7)), (760, 297)]))
link("sda", o([(654, p(8)), (760, 318)]))
link("sda", o([(654, p(9)), (730, p(9)), (730, 470), (760, 470)]))
link("scl", o([(654, p(10)), (710, p(10)), (710, 490), (760, 490)]))
link("gnd", o([(654, p(14)), (690, p(14)), (690, 510), (760, 510)]))
link("v33", o([(566, p(14)), (540, p(14)), (540, 700), (745, 700), (745, 530), (760, 530)]))
txt(548 + DX, 716 + DY, "3V3 (left row) → Mux A", "s", to=wires)
LAY = {"A": ["T1", "T7", "T12"], "B": ["L3", "L5", "S2"]}
ORDER = LAY["A"] + LAY["B"]
CH_Y = {"B": [250, 290, 330, 370], "A": [470, 510, 550, 590]}
MUX = {"B": (220, 400, "Wire · 19 / 18", [("GND", 236, "gnd"), ("3V3", 256, "v33"), ("SCL", 297, "scl"), ("SDA", 318, "sda")], 138),
       "A": (440, 620, "Wire1 · 17 / 16", [("SDA", 470, "sda"), ("SCL", 490, "scl"), ("GND", 510, "gnd"), ("3V3", 530, "v33")], 138)}
for b in "BA":
    y0, y1, bus, terms, ty = MUX[b]
    box(MX[0], y0 + DY, 120, y1 - y0)
    txt(808 + DX, y0 + DY + ty, f"Mux {b}", "t", "middle")
    txt(808 + DX, y0 + DY + ty + 14, bus, "s", "middle")
    txt(808 + DX, y0 + DY + ty + 26, "PCA9546A · 0x70", "s", "middle")
    for n, y, sig in terms:
        term(MX[0], y + DY, sig); txt(MX[0] + 9, y + DY + 3.5, n, "pl")
    for ch, y in enumerate(CH_Y[b]):
        y += DY
        pins.append(f'<rect x="{MX[1] - 8}" y="{y - 6}" width="12" height="12" rx="2" fill="{K["surface2"]}" stroke="{K["qwiic"]}" stroke-width="1.4"/>')
        txt(MX[1] - 12, y + 3.5, f"ch{ch}", "pl", "end")
        if ch == 3: txt(MX[1] + 14, y + 3.5, "free", "s", to=wires); continue
        name = LAY[b][ch]
        link("qwiic", [(MX[1], y), (IX[0], y)], cable=True)
        box(IX[0], y - 16, IX[1] - IX[0], 32)
        txt(IX[0] + 12, y + 4.5, f"IMU{ORDER.index(name) + 1} · {name}", "t")
        txt(IX[0] + 120, y + 4, "BNO085 · 0x4A", "pl")
txt(IX[0], 220 + DY - 12, "STEMMA QT / Qwiic cables · I2C 400 kHz · 3.3 V", "s")
txt(830, 750, "firmware teensy_imu_wifi 2.7", "s", "end")
txt(830, 763, "frames at 100 Hz", "s", "end")
txt(830, 785, "microSD: full copy of", "s", "end")
txt(830, 798, "every recording", "s", "end")

# ---------------- radio links ----------------
link("wifi", [(645, 150), (645, XB[2])], dash=True)
txt(637, 178, "WiFi · TCP 3333", "s", "end", wires)
txt(637, 191, "beacon UDP 3334 · imu-wifi.local", "s", "end", wires)
box(300, 230, 180, 70, "board")
txt(390, 258, "XIAO ESP32-C3", "t", "middle")
txt(390, 273, "USB dongle on the PC", "s", "middle")
txt(390, 287, "esp32_espnow_dongle 1.0", "s", "middle")
link("usb", [(390, 150), (390, 230)], cable=True)
txt(382, 214, "USB serial (COM port)", "s", "end", wires)
link("wifi", [(480, 265), (XB[0], 265)], dash=True)
txt(390, 318, "ESP-NOW · 2.4 GHz · optional second link", "s", "middle", wires)
txt(390, 331, "channel 6 and 1 Mbps by default;", "s", "middle", wires)
txt(390, 344, "the PC's own WiFi stays free", "s", "middle", wires)

# ---------------- Delsys ----------------
link("usb", [(140, 150), (140, 560)], cable=True)
txt(148, 455, "USB · Trigno Control Utility", "s", to=wires)
box(40, 560, 200, 50, "board")
txt(140, 580, "Delsys Trigno base", "t", "middle")
txt(140, 596, "classic base station", "s", "middle")
for i, s in enumerate(["1 · Trigno Avanti", "2 · Trigno Avanti", "… up to 16 slots †"]):
    y0 = 628 + i * 28; yc = y0 + 11
    link("wifi", [(48, 610), (48, yc), (60, yc)], dash=True)
    box(60, y0, 180, 22, rx=6); txt(68, yc + 4, s, "t")
txt(40, 730, "EMG 2000 Hz · AUX (accelerometer) 148.148 Hz", "s")
txt(40, 743, "obliques, erector spinae, multifidus (lab protocol)", "s")
txt(40, 756, "sensor radio: Delsys' own link †", "s")

# ---------------- GoPro ----------------
link("usb", [(750, 95), (1210, 95)], cable=True)
txt(980, 82, "USB-C, one cable per camera · Open GoPro HTTP API · 172.2X.1YZ.51:8080", "s", "middle", wires)
for i in range(3):
    yc = 78 + i * 40
    link("usb", [(1210, 95), (1210, yc), (IX[0], yc)], cable=True)
    box(IX[0], yc - 16, IX[1] - IX[0], 32)
    txt(IX[0] + 12, yc + 4.5, f"cam{i + 1} · GoPro", "t")
    txt(IX[0] + 120, yc + 4, "HERO13 Black · own SD", "pl")
txt(IX[1], 50, "video stays on each camera's SD card until downloaded after Stop · three cameras †", "s", "end")

# ---------------- notes ----------------
box(284, 470, 256, 262, "note")
N = [("sb", "Optional reset wiring †"), ("s", "dashed yellow pins on the Teensy:"), ("s", "BNO085 RST → 2 3 4 (T1 T7 T12), 5 6 9 (L3 L5 S2)"),
     ("s", "mux RST → 20 (A), 21 (B)"), ("s", "bus 3V3 switch (P-MOSFET) gate → 22 (A), 23 (B)"),
     ("s", "set in the firmware, not in the 12-wire perfboard"), ("s", "layout; on the real module: not confirmed"), None,
     ("sb", "Naming"), ("s", "firmware bus A (Wire1, 16 / 17) = perfboard"), ("s", "\"Breakout B\"; bus B (Wire, 19 / 18) = \"Breakout A\""), None,
     ("sb", "Power"), ("s", "XIAO: 5 V from Teensy VIN, not from 3V3"), ("s", "muxes and IMUs: 3.3 V from the Teensy"),
     ("s", "all signal pins are 3.3 V")]
y = 490
for n in N:
    if n is None: y += 8; continue
    txt(296, y, n[1], n[0]); y += 14.5

# ---------------- legend ----------------
y = 878
x = 40
for sig, s, cable, dash in [("v5", "5 V", 0, 0), ("v33", "3V3", 0, 0), ("gnd", "GND", 0, 0), ("scl", "SCL", 0, 0), ("sda", "SDA", 0, 0),
                            ("tx", "UART Teensy → XIAO", 0, 0), ("rx", "UART XIAO → Teensy", 0, 0), ("qwiic", "STEMMA QT cable", 1, 0),
                            ("usb", "USB cable", 1, 0), ("wifi", "radio link", 0, 1)]:
    notes.append(f'<path d="M{x},{y}L{x + 34},{y}" stroke="{K[sig]}" stroke-width="{6 if cable else 2.4}" stroke-linecap="round"'
                 f'{" stroke-dasharray=\"5 4\"" if dash else ""}/>')
    txt(x + 42, y + 3.5, s, "s", to=notes); x += 42 + len(s) * 5.6 + 26
notes.append(f'<circle cx="{x + 5}" cy="{y}" r="5" fill="{K["surface"]}" stroke="{K["warn"]}" stroke-width="1.4" stroke-dasharray="2.2 2"/>')
txt(x + 18, y + 3.5, "optional reset pin †", "s", to=notes)
txt(40, 908, "† not confirmed by the repository: reset wiring on the real module, the Trigno sensor radio (the code only talks to the Control Utility over TCP), "
             "the number of EMG sensors in use, the camera count (three were on USB on 2026-12-07).", "s", to=notes)
txt(40, 924, "Classic base station, Avanti sensors and Control Utility 3.5.9 are the lab's hardware as recorded in the project notes. "
             "Body-module layout and colours follow the GUI's wiring view (host/static/connections.js).", "s", to=notes)
txt(40, 940, "Sources: Juno31/imu-daq main b8993de · imu_wireless/README.md · firmware/teensy_imu_wifi, esp32_wifi_bridge, esp32_espnow_dongle · "
             "host/link.py, gopro.py, delsys.py, server.py · hardware/schematic", "s", to=notes)

svg = (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}">'
       f'<title>Wireless spine IMU system: overall wiring</title>'
       + "\n".join(wires + parts + pins + notes) + "</svg>\n")
open(sys.argv[1], "w", encoding="utf-8").write(svg)
