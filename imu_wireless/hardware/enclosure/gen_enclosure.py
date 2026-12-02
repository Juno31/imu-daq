"""Slim wearable enclosure for the wireless IMU logger: Teensy 4.1 and XIAO ESP32-S3 end to end, worn along the spine.

    python gen_enclosure.py   -> enclosure_base.stl, enclosure_lid.stl, enclosure.step, enclosure_*.svg

Both boards have header pins pointing DOWN with female Dupont jumpers pushed on (wires bend at the floor). Each board stands on pillars under
its middle (between its two pin rows) with 9.5 mm free below for the pins; wires run along both sides to the exits.

Top view (X along the box):
    ◄ micro-USB  [========== Teensy 4.1 ==========]  posts  [== XIAO ESP32-S3 ==]  USB-C ►
                   one wire exit ▼ (side, beside pins 16-19)
- Teensy micro-USB at the x = 0 end, XIAO USB-C at the x = L end: both cables plug in with the lid on
  (each board butts against its end wall, so the plug reaches the socket).
- Mux leads (STEMMA QT / Qwiic cables, wires soldered to the pins) leave together through one closed hole low in one long side, beside Teensy pins 16-19;
  thread the wires through before soldering from above and clamp the cables (strain relief).
- microSD: faces the XIAO, inside; open the lid (2 screws) to swap the card. Recordings also come over WiFi.
- Mounting: flat bottom with a 0.6 mm recess for an adhesive Velcro (hook) patch, about 88 x 22 mm
  (STRAP_LOOPS = True adds two loops for a 25 mm strap instead). Outside edges rounded.
- Lid: 2 x M2 self-tapping screws in the posts between the boards; open view windows over both boards
  (LEDs and chips visible), each crossed by its hold-down rib, with a ledge for an optional clear pane.
Board sizes: hardware/dimension (Teensy 60.96 x 17.78 +-0.6, PCB 1.57; XIAO 21 x 17.8; pin rows 15.24 apart).
Print in PETG or PLA, 0.2 mm layers: base upright, lid flat face down; no supports.
"""
import pathlib

import cadquery as cq

OUT = pathlib.Path(__file__).resolve().parent

# ---------------- parameters (mm) ----------------
WALL, FLOOR, LID = 1.6, 2.2, 1.6      # floor 2.2: still 1.6 under the Velcro recess
T_L, T_W, PCB = 60.96, 17.78 + 0.6, 1.6
X_L, X_W = 21.0, 17.8
DUPONT_FLAT = True             # True: pins bent 90 deg outward (or right-angle Dupont), plugs lie flat pointing sideways
                               #   -> low and wide; False: plugs straight down -> narrow and tall
if DUPONT_FLAT:
    UNDER = 2.5 + 1.5 + 2.6 + 1.0   # spacer + pin bend + flat Dupont plug (2.54 square) + margin
    SIDE = 14.0 - 1.3 + 4.0         # plug (14) reaching past the board edge (pin 1.27 inside it) + room to bend the wires
else:
    UNDER = 2.5 + 14.0 + 4.0        # spacer + Dupont plug straight down + room to bend the wires
ABOVE = 4.5                    # above the PCB: header pin stubs (~3 mm), micro-USB (2.5), USB-C (3.2)
MID = 7.0                      # gap between the boards: holds the two screw posts
STRAP_LOOPS = False            # True: two loops under the base for a 25 mm strap (instead of the Velcro pad)
STRAP_W, STRAP_T = 26.0, 2.2   # strap loop channel
VELCRO_RECESS = 0.6            # flat bottom: recess for an adhesive Velcro patch (0 = plain flat bottom)
VELCRO_MARGIN = 2.5            # rim left around the patch
SCREW_D, SCREW_CLR = 1.7, 2.3  # M2 self-tapping: pilot / lid clearance
R_OUT = 4.0
PANE = 0.0                     # ledge depth for an optional clear window pane (0 = open windows)
PIN_HIDE = 7.62 - 1.4            # window half-width: lid edge 1.4 mm inside the pin rows (15.24 apart), so the header pins stay covered

SIDE = globals().get("SIDE", 2.5)
IN_L = T_L + MID + X_L + 0.6
IN_W = max(T_W, X_W) + 2 * SIDE
IN_H = UNDER + PCB + ABOVE
L, W, H = IN_L + 2 * WALL, IN_W + 2 * WALL, IN_H + FLOOR
Z_PCB = FLOOR + UNDER                      # board underside
YC = W / 2                                 # boards centred across the box
XT0 = WALL                                 # Teensy from x = WALL (USB end against the wall)
XX0 = L - WALL - X_L                       # XIAO up to the far wall (USB-C end against the wall)
XM = XT0 + T_L + MID / 2                   # middle of the gap: screw posts
POSTS = [(XM, WALL + 2.2), (XM, W - WALL - 2.2)]
EXIT_X = WALL + 23.0                       # ONE exit for all wires, beside Teensy pins 16-19 (19.0-26.7 mm from the USB end)
EXIT_H = 5.0                               # hole height (wires pass through before soldering)
EXIT_W = 12.0                              # wide enough for both mux cables and any extra wires side by side


def box(x, y, z, dx, dy, dz):
    return cq.Workplane("XY").box(dx, dy, dz, centered=False).translate((x, y, z))


def rbox(x, y, z, dx, dy, dz, r):
    return cq.Workplane("XY").box(dx, dy, dz, centered=False).edges("|Z").fillet(r).translate((x, y, z))


def cyl(x, y, z, r, h):
    return cq.Workplane("XY").circle(r).extrude(h).translate((x, y, z))


def base():
    b = rbox(0, 0, 0, L, W, H, R_OUT).faces("<Z").edges().fillet(1.5)
    b = b.cut(rbox(WALL, WALL, FLOOR, IN_L, IN_W, IN_H + 1, max(0.5, R_OUT - WALL)))
    # pillars under the middle of each board (between the pin rows: 15.24 - 2.5 = ~12 mm free)
    for x in (XT0 + 8, XT0 + T_L - 22):          # the 2nd stays clear of the microSD socket (last ~13 mm)
        b = b.union(rbox(x, YC - 3, FLOOR, 6, 6, UNDER, 1.0))
    b = b.union(rbox(XX0 + 7, YC - 3, FLOOR, 7, 6, UNDER, 1.0))
    # end stops for both boards at the posts' line (keep them against their end walls)
    # Teensy stop: a bar bridged between the two screw posts (above the microSD card, which sticks out below the PCB)
    b = b.union(box(XT0 + T_L + 0.3, POSTS[0][1], Z_PCB, 2.0, POSTS[1][1] - POSTS[0][1], PCB + 1.5))
    b = b.union(box(XX0 - 1.5, YC - 4, FLOOR, 1.2, 8, UNDER + PCB + 1.5))   # XIAO stop: stands on the floor
    # screw posts in the gap
    for x, y in POSTS:
        b = b.union(cyl(x, y, FLOOR, 2.2, IN_H))
        b = b.cut(cyl(x, y, FLOOR + 4, SCREW_D / 2, IN_H))
    # x = 0: Teensy micro-USB (plug overmould ~11 x 8, socket 1.3 above the PCB top)
    zc = Z_PCB + PCB + 1.3
    b = b.cut(box(-1, YC - 5.75, zc - 4.0, WALL + 2, 11.5, 8.0))
    # x = L: XIAO USB-C (plug ~12.5 x 7)
    zc = Z_PCB + 2.36                         # USB-C is mid-mount: centre 2.36 above the XIAO's underside (official STEP)
    b = b.cut(box(L - WALL - 1, YC - 6.5, zc - 3.8, WALL + 2, 13.0, 7.6))
    # long side (y = W): mux lead exits, U-notches from the top down to 4 mm below the board, and a spare one
    b = b.cut(rbox(EXIT_X - EXIT_W / 2, W - WALL - 1, FLOOR + 0.6, EXIT_W, WALL + 2, EXIT_H, 0.01)
              .edges("|Y").fillet(1.2))       # closed hole near the floor: wall stays solid above it
    # Velcro patch recess in the flat bottom (FLOOR is thickened by the recess depth below)
    if VELCRO_RECESS and not STRAP_LOOPS:
        b = b.cut(rbox(VELCRO_MARGIN, VELCRO_MARGIN, -0.01, L - 2 * VELCRO_MARGIN, W - 2 * VELCRO_MARGIN,
                       VELCRO_RECESS + 0.01, 2.0))
    # strap loops under the floor (optional)
    for xc in ((L * 0.2, L * 0.8) if STRAP_LOOPS else ()):
        loop = rbox(xc - 6, -0.01, -3.8, 12, W + 0.02, 3.8, 1.5).cut(box(xc - 7, 2.0, -2.6, 14, W - 4.0, STRAP_T))
        b = b.union(loop)
    return b


def lid():
    p = rbox(0, 0, 0, L, W, LID, R_OUT).faces(">Z").edges().fillet(0.8)
    lip = rbox(WALL + 0.25, WALL + 0.25, -1.8, IN_L - 0.5, IN_W - 0.5, 1.8, 1.0).cut(
        box(WALL + 1.4, WALL + 1.4, -1.9, IN_L - 2.8, IN_W - 2.8, 2.0))
    lip = lip.cut(box(WALL - 0.1, YC - 7.0, -2.0, 3.0, 14.0, 0.8))          # notch over the Teensy micro-USB (2.5 tall)
    lip = lip.cut(box(L - WALL - 2.9, YC - 7.0, -2.0, 3.0, 14.0, 0.8))      # notch over the XIAO USB-C (top 4.46 above the PCB underside)
    p = p.union(lip)
    for x, y in POSTS:
        p = p.cut(cyl(x, y, -2.0, 2.6, 2.0))
        p = p.cut(cyl(x, y, -1, SCREW_CLR / 2, LID + 2))
    # tabs that close the cable notches from above and press the leads down
    # hold-down ribs: press on each board's middle (clear of the pin stubs along the edges)
    for x0, l, part in ((XT0 + 6, T_L - 12, 1.2), (XX0 + 4, 10.0, 2.0)):   # part: tallest part under the rib
        h = ABOVE - part - 0.4                      # rib ends 0.4 mm above it (Teensy chip 1.2, XIAO shield can 2.0)
        p = p.union(box(x0, YC - 0.6, -h, l, 1.2, h))
    # view windows over both boards (status LEDs, chips): the hold-down rib runs across each window as a thin bridge;
    # a 0.6 mm ledge around each window takes an optional clear pane (1 mm PETG/acrylic, glued) against sweat and fingers
    for x0, x1, hw in ((XT0 + 8, XT0 + T_L - 8, PIN_HIDE), (XX0 + 5, XX0 + X_L - 7, PIN_HIDE)):
        p = p.cut(box(x0, YC - hw, -1, x1 - x0, 2 * hw, LID + 2))
        if PANE:
            p = p.cut(box(x0 - 1.0, YC - hw - 1.0, LID - PANE, x1 - x0 + 2.0, 2 * hw + 2.0, PANE + 1))
    # the rib crossing each window runs through the full lid thickness, so (lid printed face down) it starts on the bed
    # instead of bridging 45 mm in mid-air
    for x0, l, part in ((XT0 + 6, T_L - 12, 1.2), (XX0 + 4, 10.0, 2.0)):
        p = p.union(box(x0, YC - 0.6, 0, l, 1.2, LID - PANE))
    return p


if __name__ == "__main__":
    b, l = base(), lid()
    cq.exporters.export(b, str(OUT / "enclosure_base.stl"), tolerance=0.02)
    cq.exporters.export(l.rotate((0, 0, 0), (1, 0, 0), 180), str(OUT / "enclosure_lid.stl"), tolerance=0.02)
    cq.Assembly().add(b, name="base").add(l, name="lid", loc=cq.Location((0, 0, H))).export(str(OUT / "enclosure.step"))
    opts = {"width": 820, "height": 420, "projectionDir": (1.0, 1.8, 1.1), "showHidden": False}
    for f in OUT.glob("enclosure_base_usb_end.svg"):
        f.unlink()
    cq.exporters.export(b, str(OUT / "enclosure_base.svg"), opt=opts)
    cq.exporters.export(l, str(OUT / "enclosure_lid.svg"), opt=dict(opts, projectionDir=(1.0, -1.8, 1.1)))
    extra = 3.8 if STRAP_LOOPS else 0.0
    print(f"outer {L:.1f} x {W:.1f} x {H + LID + extra:.1f} mm (base {H:.1f} + lid {LID:.1f}"
          + (" + strap loops 3.8)" if STRAP_LOOPS else f"); Velcro patch {L - 2 * VELCRO_MARGIN:.0f} x {W - 2 * VELCRO_MARGIN:.0f} mm"))
