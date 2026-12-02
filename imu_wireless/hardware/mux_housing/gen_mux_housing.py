"""Housing for one Adafruit PCA9546 4-channel STEMMA QT mux (product 5664): a base with a pocket cut to the board's
exact outline (no fixing holes used) and a lid that covers it. Same family as ../imu_housing (base + lid, ECG snap).

    python gen_mux_housing.py         -> stl/mux_base.stl, stl/mux_lid.stl, mux_housing.step
    python gen_mux_housing.py --test  -> stl/test_mux_coupon.stl (thin-floor base + lid: check the pocket and lid fit)

Board (Adafruit EAGLE file "PCA9546 STEMMA QT.brd" + fab print): 25.4 x 20.32 mm, corners R 2.54, PCB 1.6 (assumed).
  STEMMA QT sockets: host port centred on the left edge; channels 0/1 on the bottom edge and 3/2 on the top edge at
  x = -3.81 / +3.81 from the board centre. 5-pin header row on the right edge (V+ - SCL SDA RST, 2.54 pitch, centred).

- Base: pocket = board outline + FIT, the board drops in and cannot move. It rests on a ledge round the edge (the
  middle is recessed for solder tails). The walls have openings for the five sockets (cables plug in sideways) and
  for the header row (RST / power wires).
- Lid: a flat cover with four corner posts that slide into the pocket corners (press fit on the walls) and press
  the board down. Pull straight up to open.
- Snap socket in the centre underneath for a gel ECG electrode stud (same hole as the IMU housing).
Print the --test coupon first: pocket fit (FIT) and lid fit (LID_FIT) depend on the printer. PETG, 0.12-0.2 mm
layers, base flat bottom down, lid top face down, no supports.
"""
import pathlib
import sys

import cadquery as cq

OUT = pathlib.Path(__file__).resolve().parent

# ---------------- board (Adafruit 5664, mm; origin = board centre) ----------------
BRD_X, BRD_Y, PCB, BRD_R = 25.4, 20.32, 1.6, 2.54
SOCKET_W, SOCKET_H = 8.5, 3.2                      # STEMMA QT (JST-SH) body width / height above the PCB
SOCK_X = 3.81                                      # top / bottom sockets at x = +-3.81
HDR_HALF = 6.3                                     # header row opening, half length (5 pads at 2.54 pitch + margin)

# ---------------- housing ----------------
FIT = 0.15                                         # pocket gap round the board, each side
WALL = 1.6
FLOOR = 4.4                                        # as the IMU housing (holds the ECG snap)
LEDGE_H, LEDGE_W = 1.0, 1.2                        # board rests on a ledge this high / wide; middle recessed
TOP_CLEAR = 0.4                                    # space above the tallest part (sockets) under the lid
LID_T = 1.2
LID_FIT = 0.05                                     # lid posts <-> pocket walls, each side (press fit)
POST = 3.2                                         # lid corner post size (in x and y, from the pocket corner)
R_OUT = 1.5
SOCK_GAP = 1.0                                     # opening wider than the socket body
SNAP, SNAP_HOLE = True, 4.1                        # ECG stud hole, final value from the IMU housing

PX, PY = BRD_X + 2 * FIT, BRD_Y + 2 * FIT          # pocket
OX, OY = PX + 2 * WALL, PY + 2 * WALL              # outside
Z_PCB = FLOOR + LEDGE_H                            # board underside
Z_TOP = Z_PCB + PCB                                # board top
Z_WALL = Z_TOP + SOCKET_H + TOP_CLEAR              # top of the walls = lid underside
SPAN_TB = 2 * SOCK_X + SOCKET_W + SOCK_GAP         # one opening for both sockets on the top / bottom edge


def rrect(x, y, r, h, z=0.0):
    return cq.Workplane("XY").workplane(offset=z).rect(x, y).extrude(h).edges("|Z").fillet(r)


def base(floor=FLOOR, snap=SNAP, tag=None):
    z_pcb, z_top = floor + LEDGE_H, floor + LEDGE_H + PCB
    z_wall = z_top + SOCKET_H + TOP_CLEAR
    b = rrect(OX, OY, R_OUT, z_wall)
    b = b.cut(rrect(PX, PY, BRD_R + FIT, z_wall, z=z_pcb))                                   # pocket
    b = b.cut(rrect(PX - 2 * LEDGE_W, PY - 2 * LEDGE_W, max(BRD_R - LEDGE_W, 0.5), LEDGE_H + 0.01, z=floor))   # recess in the ledge
    h = z_wall - z_top + 0.01                                                               # openings from the board top up
    b = b.cut(cq.Workplane("XY").workplane(offset=z_top).center(-OX / 2, 0).rect(2 * WALL + 2, SOCKET_W + SOCK_GAP).extrude(h))   # host
    for sy in (-1, 1):
        b = b.cut(cq.Workplane("XY").workplane(offset=z_top).center(0, sy * OY / 2).rect(SPAN_TB, 2 * WALL + 2).extrude(h))
    b = b.cut(cq.Workplane("XY").workplane(offset=z_top).center(OX / 2, 0).rect(2 * WALL + 2, 2 * HDR_HALF).extrude(h))       # header
    if snap:
        b = b.cut(cq.Workplane("XY").circle(SNAP_HOLE / 2).extrude(floor))
    if tag:
        b = b.cut(cq.Workplane("XY").center(-7, -5).text(tag, 4.0, 0.4, halign="center", valign="center", kind="bold").mirror("YZ"))
    return b


def lid(tag=None):
    """Cover plate (bottom at z=0) with corner posts hanging down into the pocket to the board top."""
    post_h = SOCKET_H + TOP_CLEAR                       # from the lid underside down to the board top
    l = rrect(OX, OY, R_OUT, LID_T, z=0).translate((0, 0, 0))
    inner = rrect(PX - 2 * LID_FIT, PY - 2 * LID_FIT, BRD_R + FIT - LID_FIT, post_h, z=-post_h)   # pocket shape, a little smaller
    for sx in (-1, 1):
        for sy in (-1, 1):
            cx, cy = sx * (PX / 2 - POST / 2), sy * (PY / 2 - POST / 2)
            corner = cq.Workplane("XY").workplane(offset=-post_h).center(cx, cy).rect(POST, POST).extrude(post_h)
            l = l.union(corner.intersect(inner))
    if tag:
        l = l.cut(cq.Workplane("XY").workplane(offset=LID_T - 0.4).text(tag, 4.0, 1, halign="center", valign="center", kind="bold"))
    return l


def coupon():
    """Fit test: base with a 1 mm floor and no snap hole, next to the lid (printed upside down, as the real one)."""
    b = base(floor=1.0, snap=False)
    l = lid().rotate((0, 0, 0), (1, 0, 0), 180).translate((OX + 4, 0, LID_T))
    return b.union(l)


if __name__ == "__main__":
    STL = OUT / "stl"
    STL.mkdir(exist_ok=True)
    if "--test" in sys.argv:
        cq.exporters.export(coupon(), str(STL / "test_mux_coupon.stl"), tolerance=0.02, angularTolerance=0.1)
        print("test coupon: base (1 mm floor) + lid; board should drop in freely and the lid press on firmly")
        sys.exit(0)
    for old in STL.glob("mux_*.stl"):
        old.unlink()
    b, l = base(), lid()
    cq.exporters.export(b, str(STL / "mux_base.stl"), tolerance=0.02, angularTolerance=0.1)
    cq.exporters.export(l.rotate((0, 0, 0), (1, 0, 0), 180).translate((0, 0, LID_T)),         # print orientation: top down
                        str(STL / "mux_lid.stl"), tolerance=0.02, angularTolerance=0.1)
    asm = cq.Assembly().add(b, name="base").add(l.translate((0, 0, Z_WALL)), name="lid")
    asm.save(str(OUT / "mux_housing.step"))
    print(f"outside {OX:.1f} x {OY:.1f} x {Z_WALL + LID_T:.1f} mm; pocket {PX:.2f} x {PY:.2f}")
