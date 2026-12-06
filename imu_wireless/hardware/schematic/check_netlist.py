"""Compare the netlist KiCad exports from imu_system.kicad_sch with the wiring stated in the firmware.

    kicad-cli sch export netlist -o imu_system.net imu_system.kicad_sch
    python3 check_netlist.py imu_system.net

EXPECTED is written by hand from teensy_imu_wifi.ino (lines 7-16, 118-121) and esp32_wifi_bridge.ino (lines 6-9),
independently of gen_schematic.py. Reference designators: U1 Teensy, U2/U3 mux A/B, U4-U6 T1 T7 T12 (mux A ch0-2),
U7-U9 L3 L5 S2 (mux B ch0-2), U10 XIAO, J1/J2 Qwiic breakout bus A/B, Q1/Q2 + R1..R4 power switches.
"""
import re, sys

E = [
    # power
    {'U1.VIN', 'U10.5V'},
    {'U1.3V3', 'Q1.S', 'Q2.S'},
    {'U1.GND', 'U10.GND', 'J1.2', 'J2.2', 'U2.GND', 'U3.GND', 'U4.GND', 'U5.GND', 'U6.GND', 'U7.GND', 'U8.GND', 'U9.GND', 'R2.2', 'R4.2'},
    # serial link: pin 8 TX2 -> D7, pin 7 RX2 <- D6
    {'U1.8', 'U10.D7'}, {'U1.7', 'U10.D6'},
    # bus A = Wire1: 16 SCL1, 17 SDA1 -> mux A
    {'U1.16', 'J1.3', 'U2.SCL'}, {'U1.17', 'J1.4', 'U2.SDA'},
    # bus B = Wire: 19 SCL, 18 SDA -> mux B
    {'U1.19', 'J2.3', 'U3.SCL'}, {'U1.18', 'J2.4', 'U3.SDA'},
    # mux channels: A ch0 T1, ch1 T7, ch2 T12; B ch0 L3, ch1 L5, ch2 S2
    {'U2.SC0', 'U4.SCL'}, {'U2.SD0', 'U4.SDA'}, {'U2.SC1', 'U5.SCL'}, {'U2.SD1', 'U5.SDA'}, {'U2.SC2', 'U6.SCL'}, {'U2.SD2', 'U6.SDA'},
    {'U3.SC0', 'U7.SCL'}, {'U3.SD0', 'U7.SDA'}, {'U3.SC1', 'U8.SCL'}, {'U3.SD1', 'U8.SDA'}, {'U3.SC2', 'U9.SCL'}, {'U3.SD2', 'U9.SDA'},
    # IMU RST: pins 2 3 4 (T1 T7 T12), 5 6 9 (L3 L5 S2); mux RST: 20 (A), 21 (B)
    {'U1.2', 'U4.RST'}, {'U1.3', 'U5.RST'}, {'U1.4', 'U6.RST'}, {'U1.5', 'U7.RST'}, {'U1.6', 'U8.RST'}, {'U1.9', 'U9.RST'},
    {'U1.20', 'U2.RST'}, {'U1.21', 'U3.RST'},
    # power switch per bus: pin 22 (A) / 23 (B) -> 1 k -> gate; gate -> 100 k -> GND; 3V3 -> S; D -> red wire of the bus
    {'U1.22', 'R1.1'}, {'R1.2', 'Q1.G', 'R2.1'}, {'Q1.D', 'J1.1', 'U2.VIN', 'U4.VIN', 'U5.VIN', 'U6.VIN'},
    {'U1.23', 'R3.1'}, {'R3.2', 'Q2.G', 'R4.1'}, {'Q2.D', 'J2.1', 'U3.VIN', 'U7.VIN', 'U8.VIN', 'U9.VIN'},
]

s = open(sys.argv[1]).read()
nets = []
for block in re.split(r'\(net \(code', s)[1:]:
    nodes = set(f'{r}.{p}' for r, p in re.findall(r'\(node \(ref "([^"]+)"\) \(pin "([^"]+)"\)', block))
    if nodes:
        nets.append(frozenset(nodes))
NC = {'U2.SC3', 'U2.SD3', 'U3.SC3', 'U3.SD3'}      # mux channel 3: free, marked no-connect in the schematic
nc_seen = set(p for n in nets if len(n) == 1 for p in n)
nets = [n for n in nets if not (len(n) == 1 and n <= NC)]
got, exp = set(nets), set(frozenset(e) for e in E)
allpins = set().union(*got) if got else set()
print(f'KiCad netlist: {len(got)} nets, {len(allpins)} connected pins; expected {len(exp)} nets, {len(set().union(*exp))} pins')
for n in sorted(exp - got, key=sorted):
    print('MISSING / different:', sorted(n))
for n in sorted(got - exp, key=sorted):
    print('UNEXPECTED:', sorted(n))
single = [sorted(n) for n in got if len(n) < 2]
print('single-pin nets:', single)
print('no-connect pins:', sorted(nc_seen & NC))
ok = got == exp and not single and nc_seen >= NC
print('RESULT:', 'PASS' if ok else 'FAIL')
sys.exit(0 if ok else 1)
