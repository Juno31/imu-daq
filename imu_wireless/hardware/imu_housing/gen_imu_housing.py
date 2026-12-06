"""Housing for one Adafruit BNO085 (product 4754): walled base + cover lid, the same family as ../mux_housing.

    python gen_imu_housing.py   -> stl/imu_base.stl, stl/imu_lid.stl (print orientation), imu_housing.step

- Base: the board drops over four short pillars that pass through its four 2.5 mm corner holes (tight fit: it cannot
  slide or turn) and rests on a square pad in each corner. The pillars only locate the board: they stop just below
  the board's top face and do not reach the lid.
- Walls round the board, with an opening over each edge: the two STEMMA QT sockets (short edges) and the pad rows
  (long edges: RST / INT wires). The corners stay closed; the lid grips there.
- Lid: a flat cover with four corner posts that slide into the pocket corners (press fit on the walls, as the mux
  housing) and press the board down onto the pads. Pull straight up to open. Two 2.5 mm windows show the green
  power LED (one for each way round the board can sit).
- The bottom 3 mm keeps the outline of the previous housing (OX x OY), so it still drops into the pockets of the
  six-face jig (housing_jig.py); above that the body steps out at 45 degrees (prints without supports).
- Snap hole in the centre of the base (flat bottom) presses onto a gel ECG electrode's stud.
- Check the hole positions on your board with calipers before printing (HOLE_DX / HOLE_DY below). Pillar fit in the
  board (PILLAR_D) and lid fit (LID_FIT) depend on the printer.
Print PETG, 0.12-0.2 mm layers. Base: flat bottom on the bed. Lid: top face on the bed (posts up). No supports.
"""
import pathlib

import cadquery as cq

OUT = pathlib.Path(__file__).resolve().parent

# ---------------- board (Adafruit 4754, mm) ----------------
BRD_X, BRD_Y, PCB, BRD_R = 25.4, 22.86, 1.6, 2.54
HOLE_D = 2.5                       # mounting holes
HOLE_DX, HOLE_DY = 20.32, 17.78    # hole centre spacing (0.1" in from each edge)
SOCKET_W, SOCKET_H = 8.5, 3.2      # STEMMA QT JST-SH socket at the middle of each short edge (+-X), height above PCB
LED_X, LED_Y = -11.176, 4.064     # green power LED D1 from the board centre (Adafruit_BNO08x.brd: 1.524, 15.494 from the corner)
PADROW_HALF = 7.0                  # opening over the pad row on each long edge (+-Y), half length

# ---------------- housing ----------------
FLOOR = 4.4                        # holds the ECG snap hole
UNDER = 1.0                        # free space under the PCB (bottom parts / solder) = pad height
PILLAR_D = 2.40                    # through the 2.5 mm holes: tight, board cannot move (final value of the old housing)
PILLAR_SHORT = 0.2                 # pillar top stays this far below the board's top face (the lid post sits on the board)
PAD = 4.4                          # square corner pads the board rests on
FIT = 0.25                         # pocket gap round the board, each side (the pillars locate it, not the walls)
WALL = 1.5
TOP_CLEAR = 0.4                    # space above the sockets under the lid
LID_T = 1.2
LID_FIT = 0.05                     # lid posts <-> pocket walls, each side (press fit; value of the mux housing)
POST = 3.2                         # lid corner post size (value of the mux housing)
SOCK_GAP = 1.0                     # opening wider than the socket body
LED_HOLE = 2.5                     # window in the lid over the power LED; one more at the mirrored spot (board turned 180 degrees)
R_OUT = 1.2                        # corner radius of the bottom outline
JIG_MARGIN = 0.4                   # bottom outline = board + this per side: unchanged, it is what the jig pockets fit
JIG_DEPTH = 3.0                    # jig pocket depth (housing_jig.POCKET): the bottom outline is kept at least this high
# ---------------- snap socket for a gel ECG electrode (centre of the base, underneath) ----------------
SNAP = True
SNAP_HOLE = 4.1                    # plain hole for the stud head: 4.1 = test "c", printed and fits (final)
SNAP_HEAD = 4.0                    # electrode stud head diameter (standard ECG snap ~3.9-4.0; measure yours)
SNAP_MOUTH = 3.5                   # mouth: narrower than the head -> the slotted rim flexes and the head clicks past
SNAP_POCKET = 4.3                  # pocket above the mouth holds the head
SNAP_H = 3.8                       # socket depth (stud ~3.5 mm tall)
SNAP_LIP = 1.0                     # mouth lip thickness (at the bottom of the boss)
SNAP_RING = 6.0                    # flex ring outside diameter (wall ~0.85 round the pocket)
SNAP_OD = 7.8                      # groove outside diameter
SNAP_FLEX = 3.0                    # groove / slit depth from the bottom
SNAP_SLITS, SNAP_SLIT_W = 4, 0.6   # slits up the boss so the mouth can open

OX, OY = BRD_X + 2 * JIG_MARGIN, BRD_Y + 2 * JIG_MARGIN      # bottom outline (the jig's datum), as the previous housing
PKX, PKY = BRD_X + 2 * FIT, BRD_Y + 2 * FIT                # pocket
TX, TY = PKX + 2 * WALL, PKY + 2 * WALL                    # outside of the walls
STEP = (TX - OX) / 2                                       # the body steps out by this, at 45 degrees
STEP_Z = FLOOR - STEP                                      # ... starting here
assert STEP_Z >= JIG_DEPTH, "the 45 degree step starts inside the jig pocket: reduce WALL or FIT"
Z_PCB = FLOOR + UNDER              # board underside
Z_TOP = Z_PCB + PCB                # board top
Z_WALL = Z_TOP + SOCKET_H + TOP_CLEAR   # top of the walls = lid underside
TOTAL_H = Z_WALL + LID_T
HOLES = [(sx * HOLE_DX / 2, sy * HOLE_DY / 2) for sx in (-1, 1) for sy in (-1, 1)]


def rrect(x, y, r, h, z=0.0):
    return cq.Workplane("XY").workplane(offset=z).rect(x, y).extrude(h).edges("|Z").fillet(r)


def base(tag=None):
    upper = rrect(TX, TY, R_OUT + STEP, Z_WALL - STEP_Z, z=STEP_Z).faces("<Z").edges().chamfer(STEP - 0.001)   # 45 degree step
    b = rrect(OX, OY, R_OUT, STEP_Z + 0.01).union(upper)
    outer = b
    b = b.cut(rrect(PKX, PKY, BRD_R + FIT, Z_WALL, z=FLOOR))                                  # pocket, down to the floor
    for x, y in HOLES:
        sx, sy = (1 if x > 0 else -1), (1 if y > 0 else -1)
        pad = cq.Workplane("XY").workplane(offset=FLOOR - 0.01).center(x + sx * 0.6, y + sy * 0.6).rect(PAD, PAD).extrude(UNDER + 0.01)
        b = b.union(pad.intersect(outer))                                                    # corner pad, merged into the walls
        pin = cq.Workplane("XY").workplane(offset=Z_PCB - 0.01).center(x, y).circle(PILLAR_D / 2).extrude(PCB - PILLAR_SHORT + 0.01)
        b = b.union(pin.faces(">Z").edges().chamfer(0.3))                                    # short pillar: locates the board only
    h = Z_WALL - Z_TOP + 0.01                                                                # openings from the board top up
    for sx in (-1, 1):
        b = b.cut(cq.Workplane("XY").workplane(offset=Z_TOP).center(sx * TX / 2, 0).rect(2 * WALL + 2, SOCKET_W + SOCK_GAP).extrude(h))
    for sy in (-1, 1):
        b = b.cut(cq.Workplane("XY").workplane(offset=Z_TOP).center(0, sy * TY / 2).rect(2 * PADROW_HALF, 2 * WALL + 2).extrude(h))
    if SNAP:                                             # plain straight hole through the plate: press fit on the electrode stud
        b = b.cut(cq.Workplane("XY").circle(SNAP_HOLE / 2).extrude(FLOOR))
    if tag:                                              # test letter engraved in the bottom face, reads correctly from below
        t = cq.Workplane("XY").center(-7, -6).text(tag, 4.0, 0.4, halign="center", valign="center", kind="bold").mirror("YZ")
        b = b.cut(t)
    return b


def lid(tag=None):
    """Cover plate (bottom at z=0) with corner posts hanging down into the pocket to the board top."""
    post_h = SOCKET_H + TOP_CLEAR
    l = rrect(TX, TY, R_OUT + STEP, LID_T)
    inner = rrect(PKX - 2 * LID_FIT, PKY - 2 * LID_FIT, BRD_R + FIT - LID_FIT, post_h, z=-post_h)   # pocket shape, a little smaller
    for sx in (-1, 1):
        for sy in (-1, 1):
            cx, cy = sx * (PKX / 2 - POST / 2), sy * (PKY / 2 - POST / 2)
            corner = cq.Workplane("XY").workplane(offset=-post_h).center(cx, cy).rect(POST, POST).extrude(post_h)
            l = l.union(corner.intersect(inner))
    for x, y in ((LED_X, LED_Y), (-LED_X, -LED_Y)):                 # power LED windows: the board fits either way round
        l = l.cut(cq.Workplane("XY").center(x, y).circle(LED_HOLE / 2).extrude(LID_T))
    if tag:
        l = l.cut(cq.Workplane("XY").workplane(offset=LID_T - 0.4).text(tag, 4.0, 1, halign="center", valign="center", kind="bold"))
    return l


if __name__ == "__main__":
    STL = OUT / "stl"
    STL.mkdir(exist_ok=True)
    for old in STL.glob("imu_*.stl"):
        old.unlink()
    b, l = base(), lid()
    cq.exporters.export(b, str(STL / "imu_base.stl"), tolerance=0.02, angularTolerance=0.1)
    cq.exporters.export(l.rotate((0, 0, 0), (1, 0, 0), 180).translate((0, 0, LID_T)),          # print orientation: top down
                        str(STL / "imu_lid.stl"), tolerance=0.02, angularTolerance=0.1)
    asm = cq.Assembly().add(b, name="base").add(l.translate((0, 0, Z_WALL)), name="lid")
    asm.save(str(OUT / "imu_housing.step"))
    print(f"outside {TX:.1f} x {TY:.1f} x {TOTAL_H:.1f} mm; bottom outline {OX:.1f} x {OY:.2f} up to z = {STEP_Z:.2f}; pocket {PKX:.2f} x {PKY:.2f}")
