"""Generate the system schematic of the wireless IMU logger as a KiCad 7 schematic (imu_system.kicad_sch).

    python3 gen_schematic.py <out_dir>
    kicad-cli sch export pdf  -o imu_system.pdf imu_system.kicad_sch
    kicad-cli sch export netlist -o imu_system.net imu_system.kicad_sch     (then: python3 check_netlist.py)

Connections are taken from imu_wireless/firmware/teensy_imu_wifi/teensy_imu_wifi.ino (lines 7-16, 118-121) and
imu_wireless/firmware/esp32_wifi_bridge/esp32_wifi_bridge.ino (lines 6-9). The symbols are simple blocks embedded
in the file (no KiCad library needed); only the pins that are used are drawn. Nets are joined by name (net labels).
"""
import sys, os, uuid

G = 2.54
ROOT = str(uuid.uuid4())
out = []


def u():
    return str(uuid.uuid4())


FONT = '(effects (font (size 1.27 1.27)))'
SYMS = {}      # name -> dict(w, h, pins=[(name, number, side, row)])


def defsym(name, ref, left, right, w=10, hide_numbers=False):
    """left/right: lists of (pin name, pin number) or None for a gap. w in grid units (even)."""
    rows = max(len(left), len(right))
    h = (rows + 1) * G
    W = w * G
    pins, s = [], []
    for side, lst in (('L', left), ('R', right)):
        for i, p in enumerate(lst):
            if p is None:
                continue
            y = h / 2 - (i + 1) * G
            x = -W / 2 - G if side == 'L' else W / 2 + G
            pins.append((p[0], p[1], side, x, y))
            s.append(f'(pin passive line (at {x:.2f} {y:.2f} {0 if side == "L" else 180}) (length 2.54) '
                     f'(name "{p[0]}" {FONT}) (number "{p[1]}" {FONT}))')
    SYMS[name] = dict(w=W, h=h, pins=pins, ref=ref)
    return (f'(symbol "imu:{name}" {"(pin_numbers hide) " if hide_numbers else ""}(in_bom yes) (on_board yes)\n'
            f'  (property "Reference" "{ref}" (at {-W / 2:.2f} {h / 2 + 1.27:.2f} 0) (effects (font (size 1.27 1.27)) (justify left bottom)))\n'
            f'  (property "Value" "{name}" (at {-W / 2:.2f} {-h / 2 - 1.27:.2f} 0) (effects (font (size 1.27 1.27)) (justify left top)))\n'
            f'  (property "Footprint" "" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))\n'
            f'  (property "Datasheet" "" (at 0 0 0) (effects (font (size 1.27 1.27)) hide))\n'
            f'  (symbol "{name}_0_1" (rectangle (start {-W / 2:.2f} {h / 2:.2f}) (end {W / 2:.2f} {-h / 2:.2f}) (stroke (width 0.254) (type default)) (fill (type background))))\n'
            f'  (symbol "{name}_1_1" {" ".join(s)}))')


LIB = [
    defsym('Teensy_4.1', 'U',
           [('VIN (5 V)', 'VIN'), ('3.3V', '3V3'), ('GND', 'GND'), None, ('8 TX2', '8'), ('7 RX2', '7')],
           [('16 SCL1', '16'), ('17 SDA1', '17'), ('22 bus A power', '22'), ('20 mux A RST', '20'), ('2 RST', '2'), ('3 RST', '3'), ('4 RST', '4'), None,
            ('19 SCL', '19'), ('18 SDA', '18'), ('23 bus B power', '23'), ('21 mux B RST', '21'), ('5 RST', '5'), ('6 RST', '6'), ('9 RST', '9')], w=16),
    defsym('XIAO_ESP32-S3', 'U', [], [('5V', '5V'), ('GND', 'GND'), ('D7 RX (GPIO44)', 'D7'), ('D6 TX (GPIO43)', 'D6')], w=14),
    defsym('Qwiic_breakout', 'J', [('VIN', '1'), ('GND', '2'), ('SCL', '3'), ('SDA', '4')], [], w=8),
    defsym('PCA9546A_mux_5664', 'U',
           [('VIN', 'VIN'), ('GND', 'GND'), ('SCL', 'SCL'), ('SDA', 'SDA'), ('RST', 'RST')],
           [('SC0', 'SC0'), ('SD0', 'SD0'), ('SC1', 'SC1'), ('SD1', 'SD1'), ('SC2', 'SC2'), ('SD2', 'SD2'), ('SC3', 'SC3'), ('SD3', 'SD3')], w=12),
    defsym('BNO085_4754', 'U', [('VIN', 'VIN'), ('GND', 'GND'), ('SCL', 'SCL'), ('SDA', 'SDA'), ('RST', 'RST')], [], w=8),
    defsym('AO3401A_PMOS', 'Q', [('S', 'S'), ('G', 'G')], [('D', 'D')], w=6),
    defsym('R', 'R', [('', '1')], [('', '2')], w=4, hide_numbers=True),
]

body = []
NETS = {}       # net -> [(ref, pin number)]


def place(sym, ref, value, x, y, nets, nc=()):
    """nets: pin number -> net name. Draws a stub and a net label on every connected pin."""
    d = SYMS[sym]
    pins = []
    for name, num, side, px, py in d['pins']:
        pins.append(f'(pin "{num}" (uuid {u()}))')
        ax, ay = x + px, y - py
        if num in nc:
            body.append(f'(no_connect (at {ax:.2f} {ay:.2f}) (uuid {u()}))')
            continue
        net = nets[num]
        NETS.setdefault(net, []).append((ref, num))
        ex = ax - G if side == 'L' else ax + G
        body.append(f'(wire (pts (xy {ax:.2f} {ay:.2f}) (xy {ex:.2f} {ay:.2f})) (stroke (width 0) (type default)) (uuid {u()}))')
        body.append(f'(label "{net}" (at {ex:.2f} {ay:.2f} {180 if side == "L" else 0}) (effects (font (size 1.27 1.27)) (justify {"right" if side == "L" else "left"} bottom)) (uuid {u()}))')
    W, h = d['w'], d['h']
    body.append(
        f'(symbol (lib_id "imu:{sym}") (at {x:.2f} {y:.2f} 0) (unit 1) (in_bom yes) (on_board yes) (dnp no) (uuid {u()})\n'
        f'  (property "Reference" "{ref}" (at {x - W / 2:.2f} {y - h / 2 - 1.27:.2f} 0) (effects (font (size 1.27 1.27)) (justify left bottom)))\n'
        f'  (property "Value" "{value}" (at {x - W / 2:.2f} {y + h / 2 + 1.27:.2f} 0) (effects (font (size 1.27 1.27)) (justify left top)))\n'
        f'  (property "Footprint" "" (at {x:.2f} {y:.2f} 0) (effects (font (size 1.27 1.27)) hide))\n'
        f'  (property "Datasheet" "" (at {x:.2f} {y:.2f} 0) (effects (font (size 1.27 1.27)) hide))\n'
        f'  {" ".join(pins)}\n'
        f'  (instances (project "imu_system" (path "/{ROOT}" (reference "{ref}") (unit 1)))))')


def text(t, x, y, size=1.8, bold=False):
    t = t.replace('"', "'").replace('\n', '\\n')
    body.append(f'(text "{t}" (at {x:.2f} {y:.2f} 0) (effects (font (size {size} {size}){" bold" if bold else ""}) (justify left bottom)) (uuid {u()}))')


def box(x0, y0, x1, y1):
    body.append(f'(rectangle (start {x0:.2f} {y0:.2f}) (end {x1:.2f} {y1:.2f}) (stroke (width 0.2) (type dash)) (fill (type none)) (uuid {u()}))')


def gx(n):
    return n * G


# ----------------------------------------------------------------------------- placement (grid units of 2.54 mm)
# Teensy
place('Teensy_4.1', 'U1', 'Teensy 4.1', gx(34), gx(58), {
    'VIN': '+5V', '3V3': '+3V3', 'GND': 'GND', '8': 'TX2', '7': 'RX2',
    '16': 'A_SCL', '17': 'A_SDA', '22': 'A_PWR', '20': 'RST_MUXA', '2': 'RST_T1', '3': 'RST_T7', '4': 'RST_T12',
    '19': 'B_SCL', '18': 'B_SDA', '23': 'B_PWR', '21': 'RST_MUXB', '5': 'RST_L3', '6': 'RST_L5', '9': 'RST_S2'})
# XIAO
place('XIAO_ESP32-S3', 'U10', 'Seeed XIAO ESP32-S3 (WiFi bridge)', gx(30), gx(24), {'5V': '+5V', 'GND': 'GND', 'D7': 'TX2', 'D6': 'RX2'})

for k, (bus, wire, y0, imus, refs) in enumerate([('A', 'Wire1', 14, ['T1', 'T7', 'T12'], ['U4', 'U5', 'U6']),
                                                 ('B', 'Wire', 58, ['L3', 'L5', 'S2'], ['U7', 'U8', 'U9'])]):
    n = k + 1
    # power switch
    place('AO3401A_PMOS', f'Q{n}', 'AO3401A (P-MOSFET)', gx(72), gx(y0 + 4), {'S': '+3V3', 'G': f'{bus}_GATE', 'D': f'{bus}_3V3'})
    place('R', f'R{2 * n - 1}', '1 k', gx(60), gx(y0 + 11), {'1': f'{bus}_PWR', '2': f'{bus}_GATE'})
    place('R', f'R{2 * n}', '100 k', gx(78), gx(y0 + 11), {'1': f'{bus}_GATE', '2': 'GND'})
    # Qwiic breakout on the Teensy module
    place('Qwiic_breakout', f'J{n}', f'Qwiic breakout, bus {bus} ({wire})', gx(72), gx(y0 + 22),
          {'1': f'{bus}_3V3', '2': 'GND', '3': f'{bus}_SCL', '4': f'{bus}_SDA'})
    # mux
    mn = {'VIN': f'{bus}_3V3', 'GND': 'GND', 'SCL': f'{bus}_SCL', 'SDA': f'{bus}_SDA', 'RST': f'RST_MUX{bus}'}
    for c in range(3):
        mn[f'SC{c}'] = f'{bus}{c}_SCL'
        mn[f'SD{c}'] = f'{bus}{c}_SDA'
    place('PCA9546A_mux_5664', f'U{n + 1}', f'Mux {bus}: Adafruit PCA9546A (0x70)', gx(104), gx(y0 + 18), mn, nc=('SC3', 'SD3'))
    # IMUs
    for c, (name, ref) in enumerate(zip(imus, refs)):
        place('BNO085_4754', ref, f'{name}: Adafruit BNO085 (0x4A), mux {bus} ch{c}', gx(140), gx(y0 + 6 + c * 12),
              {'VIN': f'{bus}_3V3', 'GND': 'GND', 'SCL': f'{bus}{c}_SCL', 'SDA': f'{bus}{c}_SDA', 'RST': f'RST_{name}'})
    box(gx(52), gx(y0 - 4), gx(158), gx(y0 + 38))
    text(f'Bus {bus} = {wire}: Teensy pin {"16 SCL1 / 17 SDA1" if bus == "A" else "19 SCL / 18 SDA"}  ->  Qwiic breakout  ->  Qwiic cable  ->  mux {bus}  ->  {", ".join(imus)}', gx(53), gx(y0 - 2), 2.0, True)
    text('Power switch (optional): pin low = bus on, pin high = bus off.\nNot fitted: join ' + f'{bus}_3V3 to +3V3 and set BUS_PWR = -1.', gx(53), gx(y0 + 16), 1.3)
    text('Qwiic cable to mux IN:\nred 3.3 V, black GND,\nyellow SCL, blue SDA', gx(80), gx(y0 + 25), 1.3)
    text('Each mux port is a STEMMA QT socket (3.3 V, GND, SCn, SDn).\nch3 free. A0-A2 open -> address 0x70 on both muxes.', gx(92), gx(y0 + 28), 1.3)
    text('RST wires (optional): one per IMU and one per mux.\nNot fitted: set IMU_RST / MUX_RST = -1.', gx(120), gx(y0 + 37), 1.3)

box(gx(8), gx(10), gx(48), gx(34))
text('WiFi bridge: Serial2 at 1 Mbaud', gx(9), gx(12), 2.0, True)
text('Powered from Teensy VIN (5 V), not from 3.3V:\nWiFi peaks of about 350 mA. Add the U.FL antenna.', gx(9), gx(32), 1.3)
box(gx(8), gx(40), gx(48), gx(76))
text('Teensy 4.1 (only the pins in use are drawn)', gx(9), gx(42), 2.0, True)
text('Power: USB power bank -> Teensy micro-USB.\nVIN = USB 5 V.  3.3V = Teensy regulator output.\nAll signal pins are 3.3 V. Never put 5 V on a\nTeensy pin or on a Qwiic red wire.', gx(9), gx(74), 1.3)
text('Nets with the same name are connected (net labels).  Bus A = Wire1, bus B = Wire, as in the firmware.', gx(8), gx(6), 2.2, True)
text('Perfboard layout naming: its "Breakout A" (pins 18/19, Wire) is J2 here; its "Breakout B" (pins 16/17, Wire1) is J1.', gx(8), gx(8), 1.5)


def main(d):
    os.makedirs(d, exist_ok=True)
    sch = (f'(kicad_sch (version 20230121) (generator "gen_schematic.py")\n(uuid {ROOT})\n(paper "A3")\n'
           '(title_block (title "Wireless spine IMU logger: system wiring") (date "2026-12-06") (rev "1")\n'
           '  (comment 1 "Source: teensy_imu_wifi.ino lines 7-16 and 118-121, esp32_wifi_bridge.ino lines 6-9")\n'
           '  (comment 2 "Teensy 4.1 + 2 x Adafruit PCA9546A + 6 x Adafruit BNO085 + Seeed XIAO ESP32-S3"))\n'
           '(lib_symbols\n' + '\n'.join(LIB) + '\n)\n' + '\n'.join(body) +
           '\n(sheet_instances (path "/" (page "1")))\n)\n')
    open(os.path.join(d, 'imu_system.kicad_sch'), 'w', encoding='utf-8').write(sch)
    open(os.path.join(d, 'imu_system.kicad_pro'), 'w').write('{\n  "meta": {"filename": "imu_system.kicad_pro", "version": 1}\n}\n')
    print(len(NETS), 'nets,', sum(len(v) for v in NETS.values()), 'pins')


if __name__ == '__main__':
    main(sys.argv[1])
