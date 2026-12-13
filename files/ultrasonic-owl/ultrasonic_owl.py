"""Owl-shaped version of the HC-SR04 servo case (user's request 2026-12-07): the two transducers are the eyes,
the front plate grows up into the owl's head and ear tufts, hiding the header pins and the plugged-in Dupont
housing from the front.  Everything else (board location, horn recess, M2 screws, snap) is the box case
in ultrasonic_case.py, whose constants and helpers are reused here; that file is left unchanged.

Owl details (user's choice: box case + owl details, engraved, front face flat so it still prints face down):
  ear tufts   two rounded points standing up from the head's top corners (front plate only, rev 6)
  eyes        an engraved ring round each transducer hole (facial discs)
  nose        the crystal shows through an opening between the eyes (rev 3; rev 1-2 had an engraved beak),
              brows: an engraved V above it
  forehead    small engraved chevrons (feathers);  feet: 3 toe grooves each at the bottom edge
  wings       3 engraved feather scallops on each side face
Rev 1-5 had a head hood (the box went up round the housing, wires out of a slot in a tall lid, 2 snap pairs).
Rev 8 (user, 2026-12-14): the pocket 0.1 longer and 0.1 wider (CAV_GROW 0.05 -> 0.10), the lid with it.
Rev 7 (user): the head 3 mm thick (grown to the back), the solder slot a blind pocket again.
Rev 6 (user): the box is as tall as the box case again (board only, one snap pair, top-wall notch for the pins as
the box case); only the front plate goes on up as a flat owl head, lower than the hood (Y_HEAD), covering the pins
and the housing's lower part from the front.
Rev 4: no front posts, the front plate's inside lies on the board front, so the crystal stands out of the nose
and the solder slot goes through; the case is 8.2 deep.
Rev 5: the horn recess is in an L foot behind the lid (side view: an L), shaft SHAFT_BACK behind the back face;
screw heads sit on the foot top (no counterbores), no screwdriver holes in the head.
Printing: supports are set in the Bambu project (print_plate_owl.py), painted on the horn recess only.
Assembly: horn on the servo -> shell's foot on the horn, 2 x M2 x 5 from above into the foot -> Dupont plug onto
the pins (or after) -> board in from the back, pins through the top-wall notch -> lid.
"""
from __future__ import annotations

import sys
from pathlib import Path

from cadgen import build123d as bd
from cadgen import step

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ultrasonic_case as C  # noqa: E402
from ultrasonic_case import (HEADER_X, HOLES, LID_FIT, OUT_X, PIN_Z, TX_X, TX_Y,  # noqa: E402
                             Y_BOT, Z_BACK, Z_LID_IN, box, rbox, rrect_loft, ycyl, zcyl)

# rev 4 (user): no front posts: the front plate's inside lies on the board's front face, so the crystal (4.0 high,
# assumed) stands 2.0 out of the nose opening and the transducers 10.0 out of the front
Z_FRONT_IN = 0.0                    # front plate inside = board front
Z_TOP = Z_FRONT_IN + C.FRONT_T      # 2.0
# rev 5 (user): the horn recess leaves the case for an L foot behind the lid (one piece with the shell, its
# underside flush with the case bottom).  No counterbores (the MG90S screws' flange heads are bigger): the heads
# sit on the foot top, the shaft SHAFT_BACK behind the case's back face so heads and screwdriver clear it.
# The screwdriver holes in the head top and the recess / holes in the case bottom are gone (bottom wall solid).
SHAFT_BACK = 10.0                   # servo shaft (horn centre) behind the back face
SHAFT_Z = Z_BACK - SHAFT_BACK       # -16.2
FOOT_GRIP = C.SCREW_GRIP            # 1.4 over the horn plate: an M2 x 5 tip ends 1.6 under the horn, as before
Y_FOOT_TOP = C.Y_RECESS + FOOT_GRIP # foot top face; foot 3.3 thick
FOOT_EDGE = 2.4                     # foot past the hub recess at the back
FOOT_R = 4.0                        # foot's back corners, seen from above
FOOT_CHAMFER = 1.5                  # 45 deg fill in the L's inside corner (stays under the lid's bottom edge)
HORN_SCREW_HOLE = 7.0               # through the foot over the horn's own centre screw (flange head)
SCREW_HEAD_D = 5.0                  # flange head of the horn screws (assumed; only for the picture)
# the transducers' foot ring (D16.8 x 1.0) now sits inside the front plate: a D17.8 x 1.1 counterbore from inside
COLLAR_POCKET = (C.COLLAR_D + 1.0, C.COLLAR_H + 0.1)

# --- Dupont plug on the pins (not printed) ---
DUPONT_L = 14.0                     # 4-pin female housing length on the pins (assumed; measure)
DUPONT_T = 2.54
WIRE_D = 1.4                        # jumper wire (assumed)
Y_PLUG0 = C.BOARD_H / 2             # housing sits on the header plastic at the board's top edge
Y_PLUG1 = Y_PLUG0 + DUPONT_L
# rev 3 (user): the pocket 0.05 bigger all round (board edge to wall 0.5 -> 0.55); outside unchanged, the lid
# grows with the pocket (same LID_FIT)
# rev 8 (user, 2026-12-14): the pocket's length and width each 0.1 bigger again -> 0.10 a side (board edge to
# wall 0.6); the lid grows with it, the outside stays
CAV_GROW = 0.10
IN_X, IN_Y = C.IN_X + CAV_GROW, C.IN_Y + CAV_GROW
# rev 6 (user): box as tall as the box case; above it only the front plate (Z_FRONT_IN..Z_TOP) goes on up as the
# owl's head, a little lower than the hood was (user: "lower"): over the pins and the housing's lower part
Y_BOX_TOP = IN_Y + C.WALL           # box top outer face (box case: 11.9)
Y_HEAD = 18.0                       # head top edge (pins end at 15.8, housing 9.8..23.8)
# rev 7 (user): the head (above the box) 3 mm thick, grown to the back so the front stays one plane; behind the
# Dupont housing (the pin notch's width) it stays 2 mm, so the housing keeps its +-1 mm room
HEAD_T = 3.0
# --- ear tufts: hull of an apex circle and two base circles (x > 0 side) ---
# rev 2 (user: rounder): apex R2.6 instead of R1.2, the valley where a tuft meets the head top rounded R2.5
TUFT_APEX = (OUT_X - 1.9, Y_HEAD + 6.0, 2.6)     # outer edge 0.7 past the side face: leans out a little
TUFT_BASE = ((13.6, Y_HEAD - 1.0, 0.5), (OUT_X - 0.5, Y_HEAD - 4.0, 0.5))
TUFT_VALLEY_R = 2.5                 # concave corner tuft / head top
OUTLINE_R = 1.5                     # convex corners of the outline
# --- engraving ---
ENGRAVE = 0.6                       # depth on the front face (front plate 2.0 -> 1.4 left)
GROOVE = 0.8                        # line width
EYE_RING = (9.7, 10.5)              # around the D17 holes (chamfer edge at 9.1)
# rev 3 (user): the crystal shows through the front plate as the nose (the engraved beak is gone)
NOSE_CLEAR = 0.3                    # opening = crystal outline (rounded ends) + 0.3 a side
# rev 3 (user): blind pocket in the front plate's inside over the header's 4 solder joints on the board front
SOLDER_POCKET = (12.2, 3.0)         # x, y size centred on the pin row; rev 4-6: through the plate
SOLDER_DEPTH = 1.0                  # rev 7 (user): a blind pocket again, 1.0 deep from the inside (1.0 left;
                                    # 0.4 under the brow groove)
BROW = ((0.0, 3.5), (10.0, 14.0))   # one arm of the V, mirrored
CHEVRONS = ((-6.0, 14.6), (0.0, 15.0), (6.0, 14.6))   # rev 6: one row on the lower head
CHEVRON = (2.0, 1.5)                # half width, rise of each arm
TOES = (4.0, 5.5, 7.0)              # x of the toe grooves (mirrored)
TOE_Y = (Y_BOT + 2.3, Y_BOT + 4.3)  # near the bottom edge
WING_DEPTH = 0.5                    # on the side faces (side wall 1.55 -> 1.05 left)
WING_Z = -0.5                       # scallop centre, z (rev 4: thinner case; kept in front of the snap windows)
WING_R = (1.4, 2.1)
WING_Y = (3.0, 0.0, -3.0, -6.0)     # scallop centres: lower half-circles


def slot(p0, p1, w=GROOVE) -> bd.Sketch:
    (x0, y0), (x1, y1) = p0, p1
    v = bd.Vector(x1 - x0, y1 - y0)
    import math
    return (bd.Pos((x0 + x1) / 2, (y0 + y1) / 2) *
            bd.SlotCenterToCenter(v.length, w, rotation=math.degrees(math.atan2(v.Y, v.X))))


def front_art() -> bd.Sketch:
    sk = bd.Sketch()
    for sx in (-1, 1):
        sk += bd.Pos(sx * TX_X, TX_Y) * (bd.Circle(EYE_RING[1]) - bd.Circle(EYE_RING[0]))
        (x0, y0), (x1, y1) = BROW
        sk += slot((sx * x0, y0), (sx * x1, y1))
        for x in TOES:
            sk += slot((sx * x, TOE_Y[0]), (sx * x, TOE_Y[1]))
    hw, rise = CHEVRON
    for x, y in CHEVRONS:
        sk += slot((x - hw, y + rise), (x, y)) + slot((x, y), (x + hw, y + rise))
    return sk


def tuft(sx: int) -> bd.Face:
    circles = [bd.Pos(sx * x, y) * bd.Circle(r) for x, y, r in (TUFT_APEX, *TUFT_BASE)]
    return bd.make_hull([e for c in circles for e in c.edges()])


def outline() -> bd.Sketch:
    """Front outline: body + ear tufts, concave valleys rounded TUFT_VALLEY_R, convex corners OUTLINE_R."""
    sk = bd.Pos(0, (Y_BOT + Y_HEAD) / 2) * bd.Rectangle(2 * OUT_X, Y_HEAD - Y_BOT) + tuft(1) + tuft(-1)
    sk = bd.offset(bd.offset(sk, TUFT_VALLEY_R), -TUFT_VALLEY_R)
    return bd.offset(bd.offset(sk, -OUTLINE_R), OUTLINE_R)


def wings() -> bd.Part:
    out = []
    for sx in (-1, 1):
        for yc in WING_Y:
            ring = (bd.Cylinder(WING_R[1], 2 * WING_DEPTH) - bd.Cylinder(WING_R[0], 2 * WING_DEPTH + 0.4))
            ring = bd.Pos(sx * OUT_X, yc, WING_Z) * bd.Rot(0, 90, 0) * ring
            out.append(ring & box(-OUT_X - 1, OUT_X + 1, yc - WING_R[1] - 1, yc, -20, 20))
    return bd.Compound(out)


def side_cuts(dy: float) -> list:
    """Snap window and pry notch in both side walls, moved up by dy."""
    tools = []
    for sx in (-1, 1):
        x0, x1 = sorted((sx * (IN_X - 0.1), sx * (OUT_X + 0.1)))
        p = C.PRY
        tools.append(box(x0, x1, p[2] + dy - p[0] / 2, p[2] + dy + p[0] / 2, Z_BACK - 0.1, Z_LID_IN + p[1]))
        tools.append(box(x0, x1, C.WINDOW_Y[0] + dy, C.WINDOW_Y[1] + dy, *C.WINDOW_Z))
    return tools


def shell() -> bd.Part:
    face = bd.Plane.XY.offset(Z_BACK) * outline()
    body = bd.extrude(face, amount=Z_TOP - Z_BACK) & box(-OUT_X - 2, OUT_X + 2, Y_BOT - 1, Y_BOX_TOP, Z_BACK - 1, Z_TOP + 1)
    body += bd.Pos(0, 0, Z_FRONT_IN - Z_BACK) * bd.extrude(face, amount=Z_TOP - Z_FRONT_IN)    # flat owl head
    z_head = Z_TOP - HEAD_T                                                    # head grown to the back
    back = (bd.Pos(0, 0, z_head - Z_BACK) * bd.extrude(face, amount=Z_FRONT_IN - z_head + 0.01)
            & box(-OUT_X - 5, OUT_X + 5, Y_BOX_TOP - 0.01, Y_HEAD + 20, z_head - 1, Z_FRONT_IN + 1))
    back -= box(HEADER_X - C.DUPONT_W / 2, HEADER_X + C.DUPONT_W / 2, Y_BOX_TOP - 1, Y_HEAD + 20,
                z_head - 1, Z_FRONT_IN + 0.02)
    body += back
    body -= rbox(-IN_X, IN_X, -IN_Y, IN_Y, Z_BACK - 0.1, Z_FRONT_IN, 0.4 + CAV_GROW)
    # top-wall notch for the header pins (as the box case), open to the back, up to the front plate
    body -= box(HEADER_X - C.DUPONT_W / 2, HEADER_X + C.DUPONT_W / 2, IN_Y - 0.1, Y_BOX_TOP + 0.1, Z_BACK - 0.1, Z_FRONT_IN)
    body += foot()
    tools = []
    for sx in (-1, 1):
        x = sx * TX_X
        tools.append(zcyl(C.TX_HOLE, Z_FRONT_IN - 0.1, Z_TOP + 0.1, x, TX_Y))
        tools.append(zcyl(COLLAR_POCKET[0], Z_FRONT_IN - 0.1, Z_FRONT_IN + COLLAR_POCKET[1], x, TX_Y))
        tools.append(bd.Pos(x, TX_Y, Z_TOP - C.TX_CHAMFER) *
                     bd.Cone(C.TX_HOLE / 2, C.TX_HOLE / 2 + C.TX_CHAMFER + 0.01, C.TX_CHAMFER + 0.01,
                             align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)))
        tools.append(ycyl(C.SCREW_D, Y_BOT - 0.1, Y_FOOT_TOP + 0.1, sx * C.SCREW_R, SHAFT_Z))   # horn screws
    tools += side_cuts(0.0)
    tools.append(ycyl(HORN_SCREW_HOLE, Y_BOT - 0.1, Y_FOOT_TOP + 0.1, 0.0, SHAFT_Z))
    xc, yc, ln, wd, _ = C.XTAL                                                 # nose: the crystal shows
    tools.append(bd.extrude(bd.Plane.XY.offset(Z_FRONT_IN - 0.1) * bd.Pos(xc, yc) *
                            bd.SlotCenterToCenter(ln - wd, wd + 2 * NOSE_CLEAR), amount=Z_TOP - Z_FRONT_IN + 0.2))
    w, h = SOLDER_POCKET                                                       # header solder joints
    tools.append(box(HEADER_X - w / 2, HEADER_X + w / 2, C.HEADER_Y - h / 2, C.HEADER_Y + h / 2,
                     Z_FRONT_IN - 0.1, Z_FRONT_IN + SOLDER_DEPTH))
    tools.append(horn_recess())
    tools.append(bd.extrude(bd.Plane.XY.offset(Z_TOP - ENGRAVE) * front_art(), amount=ENGRAVE + 0.1))
    tools.append(wings())
    part = body - bd.Compound(tools)
    part.label = "owl_shell"
    return part


def lid() -> bd.Part:
    hx, r, c = IN_X - LID_FIT, 0.4 + CAV_GROW - LID_FIT, C.LID_LEADIN
    y0, y1 = -IN_Y + LID_FIT, IN_Y - LID_FIT
    body = rbox(-hx, hx, y0, y1, Z_BACK, Z_LID_IN - c, r)
    body += rrect_loft(-hx, hx, y0, y1, Z_LID_IN - c - 0.01, c, Z_LID_IN, r)
    for x, y in HOLES:
        body += zcyl(C.LID_POST_D, Z_LID_IN - 0.01, -C.PCB_T - C.POST_GAP, x, y)
    arm_cut = (box(hx - C.ARM_W - C.ARM_SLOT, hx - C.ARM_W, C.ARM_Y0, C.ARM_Y1 + C.ARM_SLOT, Z_BACK - 0.1, Z_LID_IN + 0.1)
               + box(hx - C.ARM_W - C.ARM_SLOT, hx + 0.1, C.ARM_Y1, C.ARM_Y1 + C.ARM_SLOT, Z_BACK - 0.1, Z_LID_IN + 0.1))
    z0, z1, z2 = C.HOOK_Z
    tip = bd.extrude(bd.Plane.XZ * bd.Polygon((hx - 0.01, z0), (hx + C.HOOK_OUT, z0), (hx + C.HOOK_OUT, z1),
                                              (hx - 0.01, z2), align=None), amount=C.HOOK_Y[1] - C.HOOK_Y[0])
    hook = box(hx - C.ARM_W, hx, *C.HOOK_Y, Z_LID_IN - 0.5, z2) + bd.Pos(0, C.HOOK_Y[1], 0) * tip
    for m in (lambda q: q, lambda q: bd.mirror(q, bd.Plane.YZ)):
        body = body - m(arm_cut) + m(hook)
    # notch in the top edge under the header / housing (as the box case)
    body -= box(HEADER_X - C.DUPONT_W / 2, HEADER_X + C.DUPONT_W / 2, y1 - C.LID_NOTCH, y1 + 0.1,
                Z_BACK - 0.1, Z_LID_IN + 0.1)
    body.label = "owl_lid"
    return body


def foot() -> bd.Part:
    """L foot behind the lid: a plate from the case bottom backwards, underside flush with Y_BOT, top at
    Y_FOOT_TOP (below the lid's bottom edge, so the lid still goes in from the back), back corners rounded
    FOOT_R, its bottom side edges rounded like the outline, a 45 deg fill in the inside corner."""
    z0 = SHAFT_Z - (C.HORN_HUB_R + C.HORN_CLEAR) - FOOT_EDGE
    plan = box(-OUT_X, OUT_X, Y_BOT, Y_FOOT_TOP, z0, Z_BACK + 0.5)
    plan = bd.fillet(plan.edges().filter_by(bd.Axis.Y).group_by(bd.Axis.Z)[0], FOOT_R)
    h = Y_FOOT_TOP + 5.0 - Y_BOT
    sec = bd.Plane.XY.offset(z0 - 1.0) * bd.Pos(0, Y_BOT + h / 2) * bd.RectangleRounded(2 * OUT_X, h, OUTLINE_R)
    f = plan & bd.extrude(sec, amount=Z_BACK + 2.0 - z0)
    t, c = Y_FOOT_TOP, FOOT_CHAMFER
    tri = bd.Plane.YZ * bd.Polygon((t - 0.01, Z_BACK + 0.3), (t + c, Z_BACK + 0.3), (t + c, Z_BACK),
                                   (t - 0.01, Z_BACK - c - 0.01), align=None)
    return f + bd.extrude(tri, amount=OUT_X - 0.01, both=True)


def horn_recess() -> bd.Part:
    return bd.Pos(0, 0, SHAFT_Z) * C.horn_recess()


def screws() -> list:
    """2 horn screws (M2 x 5 self-tapping, flange head assumed D5) on the foot top; not printed."""
    out = []
    for sx in (-1, 1):
        x = sx * C.SCREW_R
        s = (ycyl(SCREW_HEAD_D, Y_FOOT_TOP, Y_FOOT_TOP + 1.3, x, SHAFT_Z)
             + ycyl(2.0, Y_FOOT_TOP - 5.0, Y_FOOT_TOP + 0.01, x, SHAFT_Z))
        s.label, s.color = "M2 x 5 screw", bd.Color("#707070")
        out.append(s)
    return out


def to_world(shape, angle: float = 0.0):
    """Board coords -> servo frame: as the box case, with the shaft at board z = SHAFT_Z."""
    return C.to_world(bd.Pos(0, 0, -SHAFT_Z) * shape, angle)


def plug_and_wires() -> list:
    """Not printed: 4-pin Dupont housing on the pins and the 4 wires bent to the back above it."""
    out = []
    p = box(HEADER_X - 5.08, HEADER_X + 5.08, Y_PLUG0 + 0.05, Y_PLUG1, PIN_Z - DUPONT_T / 2, PIN_Z + DUPONT_T / 2)
    p.label, p.color = "Dupont housing", bd.Color("#151515")
    out.append(p)
    yb = Y_PLUG1 + 1.0 + WIRE_D / 2 + 0.6                   # wire centre after the bend
    for i, col in enumerate(("red", "yellow", "green", "#202020")):
        x = HEADER_X + (i - 1.5) * 2.54
        w = (ycyl(WIRE_D, Y_PLUG1 - 0.01, yb, x, PIN_Z) + bd.Pos(x, yb, PIN_Z) * bd.Sphere(WIRE_D / 2)
             + zcyl(WIRE_D, Z_BACK - 8.0, PIN_Z, x, yb))
        w.label, w.color = "wire", bd.Color(col)
        out.append(w)
    return out


def module_standin() -> bd.Compound:
    m = C.module_standin()
    return bd.Compound(children=list(m.children) + plug_and_wires(), label="HC-SR04 + Dupont (not printed)")


def assembly(angle: float = 0.0, explode: float = 0.0) -> bd.Compound:
    s, l = shell(), lid()
    s.color, l.color = bd.Color("#c89a64"), bd.Color("#6b4a2e")
    if explode:
        l = bd.Pos(0, 0, -explode) * l
        s = bd.Pos(0, 0, explode * 0.9) * s
        sc = [bd.Pos(0, 0, explode * 0.9) * bd.Pos(0, explode * 1.6, 0) * x for x in screws()]
    else:
        sc = screws()
    s.label, l.label = "owl_shell", "owl_lid"
    case = [to_world(p, angle) for p in (s, l, *sc)]
    m = to_world(module_standin(), angle)
    m.label = "HC-SR04 + Dupont (not printed)"
    return bd.Compound(children=case + [m, C.horn(angle), C.servo()], label="ultrasonic_owl")


@step(out="../STEP/owl_shell.step")
def owl_shell():
    return bd.Rot(180, 0, 0) * shell()                 # print pose: front plate down


@step(out="../STEP/owl_lid.step")
def owl_lid():
    return bd.Pos(0, 0, -Z_BACK) * lid()               # print pose: outer face down, posts up


@step(out="../STEP/ultrasonic_owl_assembly.step")
def ultrasonic_owl_assembly():
    return assembly()


@step(out="../STEP/ultrasonic_owl_exploded.step")
def ultrasonic_owl_exploded():
    return assembly(explode=18.0)


if __name__ == "__main__":
    owl_shell()
    owl_lid()
    ultrasonic_owl_assembly()
    ultrasonic_owl_exploded()
