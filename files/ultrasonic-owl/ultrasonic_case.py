"""Case for an HC-SR04 ultrasonic module on an MG90S servo, user's request 2026-12-07.
The case sits on the printed double-arm horn (../../mg90s_arm/out/mg90s_arm_double.step, boss down on the
spline, flat plate up) and turns with it.

Sizes from the photos us_01.jpg (front, ruler, about 36.9 px/mm) and us_03.jpg (front, turned 90 deg):
  board 44.3 x 19.6 (photo, +-0.4; the common spec is 45 x 20, the pocket takes either)
  transducers 26.4 apart (photo, corrected for their height), centres 0.5 below the board's middle (+-0.5)
  4 corner holes about 41.9 x 17.1 apart, about 1.2 from the edges (small, D1.5: not used to locate)
  header: 4 pins at 2.54, row 1.0 under the top edge, centre 0.45 toward Gnd (left from the front),
          pins lie in the board's plane and stand 6 mm past the top edge
Assumed (photos can't tell, measure and correct): transducer D16 x 12 high, PCB 1.6, crystal 4.0 high,
back components 2.5 high, pins 1.3 behind the PCB's back face.

Two printed parts + 2 M2 self-tapping screws:
  shell  front plate with two D17 transducer holes (they locate the board), walls all round, 4 posts on the
         corner pads; the bottom wall is thick: a recess for the horn plate underneath, 2 screws down through it
         into the horn's 4th holes (11.05 out, heads in counterbores inside), D5.2 hole over the horn screw;
         a notch in the top wall, open to the back, for the header pins and the Dupont plug; 2 screwdriver
         holes in the top wall over the screws; snap windows and pry notches in the side walls
  lid    plate that goes into the back opening, posts at the 4 corners on the board's back, a flexible arm
         with a hook on each side that snaps into the windows (OLED case rev 4 snap)
Assembly order: horn screwed on the servo -> shell on the horn, 2 x M2 x 5 through the top holes ->
board in from the back (transducers into the holes, pins into the top notch) -> lid -> Dupont plug from above.

Board coordinates: x across (centre 0, +x right seen from the front), y up (+y = the header edge),
z = 0 on the PCB's front face, front +z.  The servo shaft is the y axis through x = z = 0.
World (assembly): servo frame of ../../mg90s_technic (shaft on z, z = 0 under the tabs), case front toward -y.
"""
from __future__ import annotations

import sys
from pathlib import Path

from cadgen import build123d as bd
from cadgen import read_step, step

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "mg90s_technic" / "src"))
import mg90s_side_assembly as servo_parts  # noqa: E402

HORN_STEP = ROOT / "mg90s_arm" / "out" / "mg90s_arm_double.step"

# --- module (photos; see above) ---
BOARD_W, BOARD_H, PCB_T = 44.3, 19.6, 1.6
TX_D, TX_H, TX_PITCH, TX_Y = 16.0, 12.0, 26.4, -0.5     # transducers
COLLAR_D, COLLAR_H = 16.8, 1.0                          # ring at the transducer's foot (photo 2)
HOLES = [(sx * 20.95, sy * 8.55) for sx in (-1, 1) for sy in (-1, 1)]
HEADER_X, HEADER_Y = -0.45, BOARD_H / 2 - 1.0           # pin row centre
PIN_OUT = 6.0                                           # pins past the board's top edge
PIN_Z = -PCB_T - 1.3                                    # pin line behind the board (assumed)
HEADER_BACK = 2.5                                       # header plastic / tallest part on the back (assumed)
XTAL = (0.0, -7.2, 10.4, 4.1, 4.0)                      # crystal: centre x, y, length, width, height (assumed h)

# --- case ---
CLEAR = 0.5                                             # board edge to wall (board is located by the transducers)
WALL = 1.6
TX_HOLE = 17.0                                          # transducer holes (0.5 a side)
TX_CHAMFER = 0.6
FRONT_GAP = 0.4                                         # crystal to the front plate
FRONT_T = 2.0
POST_D = 3.0                                            # front posts on the corner pads
BACK_ROOM = 3.0                                         # PCB back to the lid
LID_T = 1.6
LID_FIT = 0.08                                          # lid to the opening, each side
LID_LEADIN = 0.4
LID_POST_D = 3.4
POST_GAP = 0.2                                          # lid posts 0.2 short of the board back (OLED rev 4)
# snap (OLED rev 4): in-plane arm cut into each side of the lid, hook springs into a closed side-wall window
ARM_Y0, ARM_Y1, ARM_W, ARM_SLOT = -6.0, 5.0, 1.2, 0.6
HOOK_Y = (2.0, 5.0)
HOOK_OUT = 0.5
HOOK_Z = (-4.5, -4.2, -3.6)                             # catch face, top of the vertical tip, top of the lead-in
WINDOW_Y, WINDOW_Z = (1.5, 5.5), (-4.55, -3.1)
PRY = (5.0, 0.8, -4.0)                                  # pry notch: length along y, gap above the lid face, centre y
DUPONT_W = 11.4                                         # top notch width (4-pin housing 10.2)
DUPONT_FRONT = 1.5                                      # notch reaches this far in front of the PCB front face
LID_NOTCH = 1.8                                         # notch in the lid's top edge, same width
# horn (printed double arm, measured/derived in ../../mg90s_steering/build_steering.py)
HORN_T, HORN_HUB_R, HORN_END_R, HORN_LEN = 2.0, 3.44, 1.8, 14.75
HORN_TOP = 14.5                                         # horn plate top above the servo tab underside
HORN_CLEAR = 0.2
RECESS_H = HORN_T - 0.1                                 # case presses on the plate top
SCREW_R = 11.05                                         # horn's 4th hole: 5.5 + 3 x 1.85
SCREW_D, SCREW_CB_D, SCREW_CB_H = 2.2, 4.4, 1.8
SCREW_GRIP = 1.4                                        # floor left under the screw head: M2 x 5 -> tip 1.6 under the horn
DRIVER_D = 4.6                                          # screwdriver / screw holes in the top wall
HORN_SCREW_D = 5.2                                      # over the horn's own centre screw head

Z_FRONT_IN = XTAL[4] + FRONT_GAP                        # 4.4
Z_TOP = Z_FRONT_IN + FRONT_T                            # 6.4
Z_LID_IN = -PCB_T - BACK_ROOM                           # -4.6
Z_BACK = Z_LID_IN - LID_T                               # -6.2
IN_X, IN_Y = BOARD_W / 2 + CLEAR, BOARD_H / 2 + CLEAR   # 22.65, 10.3
OUT_X = IN_X + WALL
Y_TOP = IN_Y + WALL                                     # top outer face
Y_CB = -IN_Y - SCREW_CB_H                               # counterbore floor
Y_RECESS = Y_CB - SCREW_GRIP                            # recess ceiling = horn plate top
Y_BOT = Y_RECESS - RECESS_H                             # bottom outer face
TX_X = TX_PITCH / 2


def box(x0, x1, y0, y1, z0, z1) -> bd.Part:
    return bd.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * bd.Box(x1 - x0, y1 - y0, z1 - z0)


def rbox(x0, x1, y0, y1, z0, z1, r) -> bd.Part:
    return bd.fillet(box(x0, x1, y0, y1, z0, z1).edges().filter_by(bd.Axis.Z), r)


def zcyl(d, z0, z1, x=0.0, y=0.0) -> bd.Part:
    return bd.Pos(x, y, (z0 + z1) / 2) * bd.Cylinder(d / 2, z1 - z0)


def ycyl(d, y0, y1, x=0.0, z=0.0) -> bd.Part:
    return bd.Pos(x, (y0 + y1) / 2, z) * bd.Rot(90, 0, 0) * bd.Cylinder(d / 2, y1 - y0)


def rrect_loft(x0, x1, y0, y1, z0, inset, z1, r) -> bd.Part:
    """Rounded rectangle at z0, the same inset by `inset` at z1 (lead-in chamfer)."""
    w, h = x1 - x0, y1 - y0
    c = bd.Pos((x0 + x1) / 2, (y0 + y1) / 2)
    return bd.loft([bd.Plane.XY.offset(z0) * c * bd.RectangleRounded(w, h, r),
                    bd.Plane.XY.offset(z1) * c * bd.RectangleRounded(w - 2 * inset, h - 2 * inset, max(r - inset, 0.1))])


def horn_outline(grow: float) -> bd.Face:
    """The double-arm horn's plate seen from above (hub circle + tapered arms to the end circles), grown by `grow`,
    in a plane with x along the arms; returned on Plane.XY."""
    faces = []
    for sx in (-1, 1):
        c0 = bd.Circle(HORN_HUB_R + grow)
        c1 = bd.Pos(sx * HORN_LEN, 0) * bd.Circle(HORN_END_R + grow)
        faces.append(bd.make_hull(c0.edges() + c1.edges()))
    return bd.Sketch() + faces


def horn_recess() -> bd.Part:
    """Recess for the horn plate in the bottom face: horn plate in the x-z plane, from Y_BOT up to Y_RECESS."""
    sk = bd.Plane.XZ.offset(-(Y_BOT - 0.1)) * horn_outline(HORN_CLEAR)   # Plane.XZ normal is -y
    return bd.extrude(sk, amount=Y_RECESS - Y_BOT + 0.1, dir=(0, 1, 0))


def shell() -> bd.Part:
    body = rbox(-OUT_X, OUT_X, Y_BOT, Y_TOP, Z_BACK, Z_TOP, 1.5)
    body -= rbox(-IN_X, IN_X, -IN_Y, IN_Y, Z_BACK - 0.1, Z_FRONT_IN, 0.4)
    for x, y in HOLES:                                                        # front posts on the corner pads
        body += zcyl(POST_D, 0.0, Z_FRONT_IN + 0.01, x, y)
    tools = []
    for sx in (-1, 1):
        x = sx * TX_X
        tools.append(zcyl(TX_HOLE, Z_FRONT_IN - 0.1, Z_TOP + 0.1, x, TX_Y))
        tools.append(bd.Pos(x, TX_Y, Z_TOP - TX_CHAMFER) *
                     bd.Cone(TX_HOLE / 2, TX_HOLE / 2 + TX_CHAMFER + 0.01, TX_CHAMFER + 0.01,
                             align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)))
        # horn screws: through the floor, head counterbore from inside; screwdriver hole in the top wall
        x = sx * SCREW_R
        tools.append(ycyl(SCREW_D, Y_BOT - 0.1, -IN_Y + 0.1, x, 0.0))
        tools.append(ycyl(SCREW_CB_D, Y_CB, -IN_Y + 0.1, x, 0.0))
        tools.append(ycyl(DRIVER_D, IN_Y - 0.1, Y_TOP + 0.1, x, 0.0))
        # pry notch and closed snap window in each side wall
        x0, x1 = sorted((sx * (IN_X - 0.1), sx * (OUT_X + 0.1)))
        tools.append(box(x0, x1, PRY[2] - PRY[0] / 2, PRY[2] + PRY[0] / 2, Z_BACK - 0.1, Z_LID_IN + PRY[1]))
        tools.append(box(x0, x1, *WINDOW_Y, *WINDOW_Z))
    tools.append(ycyl(HORN_SCREW_D, Y_BOT - 0.1, -IN_Y + 0.1))
    tools.append(horn_recess())
    tools.append(box(HEADER_X - DUPONT_W / 2, HEADER_X + DUPONT_W / 2, IN_Y - 0.1, Y_TOP + 0.1,
                     Z_BACK - 0.1, DUPONT_FRONT))
    part = body - bd.Compound(tools)
    part.label = "us_shell"
    return part


def lid() -> bd.Part:
    hx, hy, r, c = IN_X - LID_FIT, IN_Y - LID_FIT, 0.4 - LID_FIT, LID_LEADIN
    body = rbox(-hx, hx, -hy, hy, Z_BACK, Z_LID_IN - c, r)
    body += rrect_loft(-hx, hx, -hy, hy, Z_LID_IN - c - 0.01, c, Z_LID_IN, r)
    for x, y in HOLES:
        body += zcyl(LID_POST_D, Z_LID_IN - 0.01, -PCB_T - POST_GAP, x, y)
    arm_cut = (box(hx - ARM_W - ARM_SLOT, hx - ARM_W, ARM_Y0, ARM_Y1 + ARM_SLOT, Z_BACK - 0.1, Z_LID_IN + 0.1)
               + box(hx - ARM_W - ARM_SLOT, hx + 0.1, ARM_Y1, ARM_Y1 + ARM_SLOT, Z_BACK - 0.1, Z_LID_IN + 0.1))
    z0, z1, z2 = HOOK_Z
    tip = bd.extrude(bd.Plane.XZ * bd.Polygon((hx - 0.01, z0), (hx + HOOK_OUT, z0), (hx + HOOK_OUT, z1), (hx - 0.01, z2),
                                              align=None), amount=HOOK_Y[1] - HOOK_Y[0])
    hook = box(hx - ARM_W, hx, *HOOK_Y, Z_LID_IN - 0.5, z2) + bd.Pos(0, HOOK_Y[1], 0) * tip
    for m in (lambda q: q, lambda q: bd.mirror(q, bd.Plane.YZ)):
        body = body - m(arm_cut) + m(hook)
    body -= box(HEADER_X - DUPONT_W / 2, HEADER_X + DUPONT_W / 2, hy - LID_NOTCH, hy + 0.1, Z_BACK - 0.1, Z_LID_IN + 0.1)
    part = body
    part.label = "us_lid"
    return part


def module_standin() -> bd.Compound:
    """Not printed: the HC-SR04 for the checks and pictures."""
    parts = []

    def add(shape, label, color):
        shape.label, shape.color = label, bd.Color(color)
        parts.append(shape)

    pcb = box(-BOARD_W / 2, BOARD_W / 2, -BOARD_H / 2, BOARD_H / 2, -PCB_T, 0.0)
    for x, y in HOLES:
        pcb -= zcyl(1.5, -PCB_T - 0.1, 0.1, x, y)
    add(pcb, "board", "#1f5fa8")
    for sx in (-1, 1):
        tx = zcyl(COLLAR_D, 0.0, COLLAR_H, sx * TX_X, TX_Y) + zcyl(TX_D, COLLAR_H - 0.01, TX_H, sx * TX_X, TX_Y)
        tx -= zcyl(TX_D - 1.6, TX_H - 1.0, TX_H + 0.1, sx * TX_X, TX_Y)
        add(tx, "transducer", "#c8ccd0")
    xc, yc, ln, wd, h = XTAL
    add(rbox(xc - ln / 2, xc + ln / 2, yc - wd / 2, yc + wd / 2, 0.0, h, 1.9), "crystal", "#b0b4b8")
    add(box(HEADER_X - 5.08, HEADER_X + 5.08, BOARD_H / 2 - 2.5, BOARD_H / 2, -PCB_T - HEADER_BACK, -PCB_T),
        "header", "#202020")
    for i in range(4):
        x = HEADER_X + (i - 1.5) * 2.54
        add(box(x - 0.32, x + 0.32, HEADER_Y - 0.32, BOARD_H / 2 + PIN_OUT, PIN_Z - 0.32, PIN_Z + 0.32),
            "header pin", "gold")
    add(box(-9.0, 9.0, -4.0, 4.0, -PCB_T - 1.75, -PCB_T), "ICs (back)", "#202020")
    return bd.Compound(children=parts, label="HC-SR04 (not printed)")


def screws() -> list[bd.Part]:
    """2 x M2 x 5 self-tapping (head D3.8 x 1.3) in the counterbores; not printed."""
    out = []
    for sx in (-1, 1):
        s = ycyl(3.8, Y_CB, Y_CB + 1.3, sx * SCREW_R) + ycyl(2.0, Y_CB - 5.0, Y_CB + 0.01, sx * SCREW_R)
        s.label, s.color = "M2 x 5 screw", bd.Color("#707070")
        out.append(s)
    return out


# --- world placement: board coords -> servo frame (shaft on z, z = 0 under the tabs), front toward -y ---
Z_CASE = HORN_TOP - Y_RECESS                            # world z of board y = 0


def to_world(shape, angle: float = 0.0):
    return bd.Rot(0, 0, angle) * bd.Pos(0, 0, Z_CASE) * bd.Rot(90, 0, 0) * shape


def horn(angle: float = 0.0) -> bd.Part:
    h = bd.Rot(0, 0, angle) * bd.Pos(0, 0, HORN_TOP) * bd.Rot(180, 0, 0) * read_step(str(HORN_STEP))
    h.label, h.color = "double-arm horn (mg90s_arm)", bd.Color("white")
    return h


def servo() -> bd.Part:
    s = servo_parts.servo()
    s.label, s.color = "MG90S (not printed)", bd.Color("#4b2a7a")
    return s


def assembly(angle: float = 0.0, explode: float = 0.0) -> bd.Compound:
    s, l = shell(), lid()
    s.color, l.color = bd.Color("#e8e8e8"), bd.Color("#5a6470")
    mod = module_standin()
    if explode:
        l = bd.Pos(0, 0, -explode) * l
        s = bd.Pos(0, 0, explode * 0.9) * s
        sc = [bd.Pos(0, 0, explode * 0.9) * bd.Pos(0, explode * 1.6, 0) * x for x in screws()]
    else:
        sc = screws()
    s.label, l.label = "us_shell", "us_lid"
    case = [to_world(p, angle) for p in (s, l)] + [to_world(p, angle) for p in sc]
    m = to_world(mod, angle)
    m.label = "HC-SR04 (not printed)"
    return bd.Compound(children=case + [m, horn(angle), servo()], label="ultrasonic_case")


@step(out="../STEP/us_shell.step")
def us_shell():
    return bd.Rot(180, 0, 0) * shell()                 # print pose: front plate down


@step(out="../STEP/us_lid.step")
def us_lid():
    return bd.Pos(0, 0, -Z_BACK) * lid()               # print pose: outer face down, posts up


@step(out="../STEP/ultrasonic_case_assembly.step")
def ultrasonic_case_assembly():
    return assembly()


@step(out="../STEP/ultrasonic_case_exploded.step")
def ultrasonic_case_exploded():
    return assembly(explode=18.0)


if __name__ == "__main__":
    us_shell()
    us_lid()
    ultrasonic_case_assembly()
    ultrasonic_case_exploded()
