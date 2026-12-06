"""Six-face calibration jig for six BNO085s in their housings (gen_imu_housing.py).

    python housing_jig.py   -> stl/housing_jig.stl, housing_jig.png (preview)

Same idea as the bare-board jig (hardware/jig/imu_jig.py), remade for the housings:
- A block with one pocket per housing on the top face, 3 x 2, all the same way round (STEMMA QT sockets along X).
  The housing's flat bottom drops into its pocket (the base plate's edges are the datum: push it into the -X/-Y
  corner); the pocket walls hold it (STUD = True adds a snap stud in each floor). Pull the housing straight up to take it out (finger notches at +Y).
- Pockets are labelled (just +X of each) with the IMU that goes in them: row 1 (-Y) T1 T7 T12, row 2 (+Y) L3 L5 S2.
- The other five faces are flat reference faces; 4 corner feet on the top face stand taller than the housings, so the
  jig can rest on any of its 6 faces. Die pips mark each face:
      +Z = 1 (on a foot)   -Z = 6   +X = 2   -X = 5   +Y = 3   -Y = 4   (opposite faces add up to 7)
  Engraved arrows on the top face show the jig's +X and +Y.
- Housing X/Y = jig X/Y. Calibration: warm up 10-15 min, then hold the jig still on each of its 6 faces for >= 15 s.
Print PLA-CF or PLA, 15 % infill, top face up, no supports (the studs print upright; the 0.5 mm overhang under
each head is a short taper).
"""
import math
import pathlib

import cadquery as cq

import gen_imu_housing as H

OUT = pathlib.Path(__file__).resolve().parent

# ---------------- parameters (mm) ----------------
NAMES = [["T1", "T7", "T12"], ["L3", "L5", "S2"]]      # rows from -Y to +Y, columns from -X to +X
CLR = 0.15                         # pocket clearance per side
POCKET = 3.0                       # pocket depth (the housing's 4.4 mm base plate sits 1.4 mm proud)
GAP_X = 16.0                       # between pockets along X: STEMMA QT plugs and cables
GAP_Y = 10.0                       # between pockets along Y (labels)
MARGIN = 14.0                      # outer border: feet, pips, arrows
BODY_Z = 52.0
CHAMFER = 1.0
FOOT, FOOT_H = 12.0, 11.0          # corner feet on the top face (must clear the housings: checked below)
NOTCH_R = 4.0                      # finger notch at the +Y edge of each pocket
PIP_D, PIP_DEPTH = 4.0, 0.8
LABEL_H, LABEL_DEPTH = 5.0, 0.6
STUD = False                       # True: a snap stud in each pocket floor (clicks into the housing's socket)
# snap stud = a gel-electrode stud: neck, then a head that the housing's mouth clicks over
STUD_NECK_D = 3.0
STUD_NECK_H = H.SNAP_LIP + 0.15    # neck height = the housing's mouth lip (+ a little play)
STUD_HEAD_D = H.SNAP_HEAD          # 4.0, as an electrode
STUD_TOP = H.SNAP_H - 0.3          # head top stays below the socket ceiling

PX, PY = H.OX + 2 * CLR, H.OY + 2 * CLR
BX = 2 * MARGIN + 3 * PX + 2 * GAP_X
BY = 2 * MARGIN + 2 * PY + GAP_Y
BZ = BODY_Z


def housing_top():
    """Highest point of a housing above its bottom (lid arches)."""
    return max(H.Z_LID + H.SOCKET_H + 0.3 - H.TOP_CLEAR + H.LID_T, H.Z_LID + H.LID_H + H.TIP)


def pocket_centres():
    for r in range(2):
        for c in range(3):
            yield NAMES[r][c], MARGIN + c * (PX + GAP_X) + PX / 2, MARGIN + r * (PY + GAP_Y) + PY / 2


def stud(x, y, z0):
    neck = cq.Workplane("XY").workplane(offset=z0).center(x, y).circle(STUD_NECK_D / 2).extrude(STUD_NECK_H)
    head = (cq.Workplane("XY").workplane(offset=z0 + STUD_NECK_H).center(x, y).circle(STUD_NECK_D / 2)
            .workplane(offset=0.4).circle(STUD_HEAD_D / 2).loft())                  # 45-ish under the head: pulls out
    head = head.union(cq.Workplane("XY").workplane(offset=z0 + STUD_NECK_H + 0.4).center(x, y)
                      .circle(STUD_HEAD_D / 2).extrude(STUD_TOP - STUD_NECK_H - 0.4))
    head = head.faces(">Z").edges().chamfer(0.5)                                   # lead-in
    return neck.union(head)


def pips(n, s):
    return {1: [(0, 0)], 2: [(-s, -s), (s, s)], 3: [(-s, -s), (0, 0), (s, s)],
            4: [(-s, -s), (s, -s), (-s, s), (s, s)], 5: [(-s, -s), (s, -s), (0, 0), (-s, s), (s, s)],
            6: [(-s, -s), (s, -s), (-s, 0), (s, 0), (-s, s), (s, s)]}[n]


def build():
    assert FOOT_H >= housing_top() - POCKET + 1.5, f"FOOT_H too low: housings stand {housing_top() - POCKET:.1f} mm proud"
    j = cq.Workplane("XY").box(BX, BY, BZ, centered=False).edges().chamfer(CHAMFER)
    for fx in (0, BX - FOOT):
        for fy in (0, BY - FOOT):
            j = j.union(cq.Workplane("XY").workplane(offset=BZ - 1).center(fx + FOOT / 2, fy + FOOT / 2)
                        .box(FOOT, FOOT, FOOT_H + 1, centered=(True, True, False)).edges().chamfer(CHAMFER))
    floor = BZ - POCKET
    for name, cx, cy in pocket_centres():
        p = (cq.Workplane("XY").workplane(offset=floor).center(cx, cy)
             .rect(PX, PY).extrude(POCKET + 1).edges("|Z").fillet(H.R_OUT + CLR))
        p = p.union(cq.Workplane("XY").workplane(offset=floor).center(cx, cy + PY / 2).circle(NOTCH_R).extrude(POCKET + 1))
        j = j.cut(p)
        if STUD:
            j = j.union(stud(cx, cy, floor - 0.01))
        j = j.cut(cq.Workplane("XY").workplane(offset=BZ - LABEL_DEPTH).center(cx + PX / 2 + min(GAP_X, MARGIN) / 2, cy)
                  .text(name, LABEL_H, LABEL_DEPTH + 1, halign="center", valign="center", kind="bold"))   # +X of its pocket
    # pips: one face each, die style
    s = min(8.0, BZ / 4)
    cut = lambda wp: wp.circle(PIP_D / 2).extrude(PIP_DEPTH * 2, both=True)
    for u, v in pips(1, s):
        j = j.cut(cut(cq.Workplane("XY").workplane(offset=BZ + FOOT_H).center(BX - FOOT / 2 + u, BY - FOOT / 2 + v)))
    for u, v in pips(6, s):
        j = j.cut(cut(cq.Workplane("XY").center(BX / 2 + u, BY / 2 + v)))
    for n, x in ((2, BX), (5, 0)):
        for u, v in pips(n, s):
            j = j.cut(cut(cq.Workplane("YZ").workplane(offset=x).center(BY / 2 + u, BZ / 2 + v)))
    for n, y in ((3, BY), (4, 0)):
        for u, v in pips(n, s):
            j = j.cut(cut(cq.Workplane("XZ").workplane(offset=-y).center(BX / 2 + u, BZ / 2 + v)))
    # +X / +Y arrows in the -X,-Y top corner, past the corner foot
    L, w, hd = MARGIN * 1.6, 2.0, 5.0
    arrow = [(0, -w / 2), (L - hd, -w / 2), (L - hd, -hd / 2), (L, 0), (L - hd, hd / 2), (L - hd, w / 2), (0, w / 2)]
    ax = cq.Workplane("XY").workplane(offset=BZ - PIP_DEPTH).polyline(arrow).close().extrude(PIP_DEPTH + 1)
    j = j.cut(ax.translate((FOOT + 3, MARGIN / 2, 0)))
    j = j.cut(ax.rotate((0, 0, 0), (0, 0, 1), 90).translate((MARGIN / 2, FOOT + 3, 0)))
    for txt, x, y in (("X", FOOT + 3 + L + 2, MARGIN / 2), ("Y", MARGIN / 2, FOOT + 3 + L + 4)):
        j = j.cut(cq.Workplane("XY").workplane(offset=BZ - PIP_DEPTH).center(x, y)
                  .text(txt, 5, PIP_DEPTH + 1, halign="left" if txt == "X" else "center", valign="center", kind="bold"))
    return j


def stability():
    Ht = BZ + FOOT_H
    for face, base, height in (("+/-Z", min(BX, BY), Ht), ("+/-Y", min(BX, Ht), BY), ("+/-X", min(BY, Ht), BX)):
        print(f"  resting on {face}: tips over past {math.degrees(math.atan(base / height)):.0f} deg")


if __name__ == "__main__":
    j = build()
    cq.exporters.export(j, str(OUT / "stl" / "housing_jig.stl"), tolerance=0.03, angularTolerance=0.1)
    print(f"jig {BX:.1f} x {BY:.1f} x {BZ:.1f} mm (+{FOOT_H} feet), housings stand {housing_top() - POCKET:.1f} mm proud")
    stability()
