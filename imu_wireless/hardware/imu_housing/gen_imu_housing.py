"""Housing for one Adafruit BNO085 (product 4754): base with four locating pillars + open frame lid that clips on.

    python gen_imu_housing.py   -> stl/imu_base.stl (final), stl/imu_lid.stl (final), imu_housing.step

- Base: the board drops over four pillars that pass through its four 2.5 mm corner holes (tight fit: it cannot slide
  or turn) and rests on a square pad in each corner. No walls: a flat plate, the
  STEMMA QT sockets free on both sides. Push the lid down the pillars until it presses on the board: the holes grip anywhere along them (press fit).
- Lid: a rectangular frame only (centre open: chip and LED visible). Four plain round holes, a press fit on the
  pillars (the chamfered pillar tips lead them in). Pull straight up to open.
- Check the hole positions on your board with calipers before printing (HOLE_DX / HOLE_DY below), and print one
  test pair: pillar fit in the board (PILLAR_D) and lid clip (CLIP_D) depend on the printer.
- Snap socket in the centre of the base plate (flat bottom) clips onto a gel ECG electrode's stud (SNAP_* below; measure the stud).
Print PETG (flexes better than PLA for the snap), 0.12-0.2 mm layers. Base: flat bottom on the bed (the socket
opens downward; its ceiling bridges), lid flat side down. No supports.
"""
import pathlib

import cadquery as cq

OUT = pathlib.Path(__file__).resolve().parent

# ---------------- board (Adafruit 4754, mm) ----------------
BRD_X, BRD_Y, PCB = 25.4, 22.86, 1.6
HOLE_D = 2.5                       # mounting holes
HOLE_DX, HOLE_DY = 20.32, 17.78    # hole centre spacing (0.1" in from each edge)
SOCKET_W, SOCKET_H = 8.5, 3.2      # STEMMA QT JST-SH socket at the middle of each short (y) edge, height above PCB
TOP_CLEAR = 0.0                    # lid pushed down onto the board (clamps it); arches clear the 3.2 mm sockets

# ---------------- housing ----------------
FIT = 0.10                         # gap board <-> walls (each side)
WALL, FLOOR = 0.3, 4.4              # WALL = plate margin around the board (no walls)
UNDER = 1.0                        # free space under the PCB (bottom parts / solder) = shoulder height
PILLAR_D = 2.40                    # through the 2.5 mm holes: tight, board cannot move (try 2.35-2.45)
PAD = 4.4                          # square corner pads the board rests on (as in the reference)
LID_T = 1.2
RELIEF = 1.2                       # lid underside clears the SMD parts by this; it touches the board only on a boss round each hole
BOSS_D = 4.0                       # boss under each lid hole (sits on the hole's plated ring)
LID_H = LID_T + RELIEF             # total lid frame height
FRAME = 4.4                        # lid border width (covers the holes; centre opening = board minus 2 x ~4.6)
CLIP_D = 2.70                      # lid hole: printed and fits the 2.40 pillars (final; 2.45-2.55 were too tight)
TIP = 2.5                          # pillar sticks out above the lid by this, chamfered as a lead-in
R_OUT = 1.2
# ---------------- snap socket for a gel ECG electrode (centre of the base, underneath) ----------------
SNAP = True
SNAP_HOLE = 4.0                    # plain hole for the stud head: 4.0 printed and fits (final, user 2026-12-11); 4.1 (test "c") was wanted a bit tighter
SNAP_HEAD = 4.0                    # electrode stud head diameter (standard ECG snap ~3.9-4.0; measure yours)
SNAP_MOUTH = 3.5                   # mouth: narrower than the head -> the slotted rim flexes and the head clicks past
SNAP_POCKET = 4.3                  # pocket above the mouth holds the head
SNAP_H = 3.8                       # socket depth (stud ~3.5 mm tall)
SNAP_LIP = 1.0                     # mouth lip thickness (at the bottom of the boss)
SNAP_RING = 6.0                    # flex ring outside diameter (wall ~0.85 round the pocket)
SNAP_OD = 7.8                      # groove outside diameter
SNAP_FLEX = 3.0                    # groove / slit depth from the bottom
SNAP_SLITS, SNAP_SLIT_W = 4, 0.6   # slits up the boss so the mouth can open

IN_X, IN_Y = BRD_X + 2 * FIT, BRD_Y + 2 * FIT
OX, OY = IN_X + 2 * WALL, IN_Y + 2 * WALL
Z_PCB = FLOOR + UNDER              # board underside
Z_LID = Z_PCB + PCB + TOP_CLEAR    # lid underside = top of the walls
HOLES = [(sx * HOLE_DX / 2, sy * HOLE_DY / 2) for sx in (-1, 1) for sy in (-1, 1)]


def base(tag=None):
    b = cq.Workplane("XY").box(OX, OY, FLOOR, centered=(True, True, False)).edges("|Z").fillet(R_OUT)   # flat plate, no walls
    for x, y in HOLES:
        cx, cy = x + (1 if x > 0 else -1) * 0.6, y + (1 if y > 0 else -1) * 0.6        # pad pushed into the corner
        pad = cq.Workplane("XY").workplane(offset=FLOOR - 0.01).center(cx, cy).rect(PAD, PAD).extrude(UNDER + 0.01)
        pad = pad.intersect(cq.Workplane("XY").box(OX, OY, 50, centered=(True, True, False)).edges("|Z").fillet(R_OUT))
        b = b.union(pad)                                  # trimmed to the plate outline: no overhang at the corners
        top = Z_LID + LID_H + TIP
        pin = cq.Workplane("XY").workplane(offset=Z_PCB).center(x, y).circle(PILLAR_D / 2).extrude(top - Z_PCB)
        pin = pin.faces(">Z").edges().chamfer(0.35)               # one diameter all the way; lead-in for the lid
        b = b.union(pin)
    if SNAP:                                             # plain blind hole from the flat bottom: press fit on the electrode stud
        cut = cq.Workplane("XY").circle(SNAP_HOLE / 2).extrude(FLOOR)   # plain straight hole through the plate: no chamfer, no roof
        b = b.cut(cut)
    if tag:                                              # test letter engraved in the bottom face, reads correctly from below
        t = cq.Workplane("XY").center(-7, -6).text(tag, 4.0, 0.4, halign="center", valign="center", kind="bold").mirror("YZ")
        b = b.cut(t)
    return b


def lid(tag=None):
    l = cq.Workplane("XY").box(OX, OY, LID_H, centered=(True, True, False)).edges("|Z").fillet(R_OUT)
    l = l.cut(cq.Workplane("XY").box(OX - 2 * (WALL + FIT + FRAME), OY - 2 * (WALL + FIT + FRAME), LID_H * 3).edges("|Z").fillet(1.0))
    relief = cq.Workplane("XY").box(OX + 2, OY + 2, RELIEF, centered=(True, True, False))     # underside pocket over the parts
    for x, y in HOLES:
        sx, sy = (1 if x > 0 else -1), (1 if y > 0 else -1)          # full-height corner block from the hole outward (flush, nothing sticks out)
        cx, cy = (x - sx * BOSS_D / 2 + sx * (OX / 2 + 1)) / 2, (y - sy * BOSS_D / 2 + sy * (OY / 2 + 1)) / 2
        relief = relief.cut(cq.Workplane("XY").center(cx, cy)
                            .rect(abs(OX / 2 + 1 - abs(x) + BOSS_D / 2), abs(OY / 2 + 1 - abs(y) + BOSS_D / 2)).extrude(RELIEF))
    l = l.cut(relief)
    rise = SOCKET_H + 0.3 - TOP_CLEAR                     # over each STEMMA QT socket the frame arches up (one piece)
    for sx in (-1, 1):
        cx, bw = sx * (OX / 2 - (WALL + FIT + FRAME) / 2), WALL + FIT + FRAME
        l = l.cut(cq.Workplane("XY").center(cx, 0).rect(bw + 0.2, SOCKET_W + 1.0).extrude(LID_H))
        arch = cq.Workplane("XY").center(cx, 0).rect(bw, SOCKET_W + 1.0 + 2 * 1.4).extrude(rise + LID_T)
        arch = arch.cut(cq.Workplane("XY").center(cx, 0).rect(bw + 1, SOCKET_W + 1.0 + 2 * 1.4 + 1).extrude(RELIEF))
        arch = arch.cut(cq.Workplane("XY").center(cx, 0).rect(bw + 1, SOCKET_W + 1.0).extrude(rise))
        l = l.union(arch)
    for x, y in HOLES:                                    # plain round holes: a light press fit on the pillars
        l = l.cut(cq.Workplane("XY").center(x, y).circle(CLIP_D / 2).extrude(LID_H))
    if tag:                                              # test letter engraved in the top of the -Y frame side
        l = l.cut(cq.Workplane("XY").workplane(offset=LID_H - 0.4).center(0, -(OY / 2 - (WALL + FIT + FRAME) / 2))
                  .text(tag, 3.0, 1, halign="center", valign="center", kind="bold"))
    return l


if __name__ == "__main__":
    STL = OUT / "stl"
    STL.mkdir(exist_ok=True)
    for old in STL.glob("imu_*.stl"):
        old.unlink()
    cq.exporters.export(base(), str(STL / "imu_base.stl"), tolerance=0.02, angularTolerance=0.1)   # final (was test "c")
    cq.exporters.export(lid(), str(STL / "imu_lid.stl"), tolerance=0.02, angularTolerance=0.1)     # final (2.7 mm holes)
    b, l = base(), lid()
    asm = cq.Assembly().add(b, name="base").add(l.translate((0, 0, Z_LID)), name="lid")
    asm.save(str(OUT / "imu_housing.step"))
    print(f"outside {OX:.1f} x {OY:.1f} x {Z_LID + LID_H:.1f} mm (pillar tips +{TIP})")
