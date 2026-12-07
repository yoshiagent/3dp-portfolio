"""Plain case for a 0.96" I2C OLED module (SSD1306 type, VCC/GND/SCL/SDA), user's request 2026-12-07.
Board 28.9 wide x 27.2 high (user's measurement); everything else from the photos oled_1.jpg (back) and
oled_2.jpg (front), about 53 px/mm, and typical values for this module where the photos can't tell (thickness).

Two printed parts, no hardware:
  shell  front plate with the display window, walls all round; the board sits on 4 posts at its mounting holes,
         pegs on the posts go through the holes and locate it
  lid    plate that presses into the shell's back opening; 4 posts clamp the board from behind (the pegs' tips go
         into them), a slot lets a 4-pin Dupont plug onto the header pins (straight, out of the back)

Coordinates: x across the board (centre 0), y up (+y = the header edge), z = 0 on the PCB's front face, front up.
Board position from its top-left corner as in the front photo: board_xy(xb, yb).
"""
from __future__ import annotations

from cadgen import build123d as bd
from cadgen import step

# --- module (front photo, top-left origin; typical thicknesses) ---
BOARD_W, BOARD_H, PCB_T = 28.9, 27.2, 1.2
GLASS = (0.3, 28.2, 3.2, 23.3)            # glass panel xb0, xb1, yb0, yb1
GLASS_T = 1.5                              # glass + adhesive on the front
VIEW = (14.45, 11.3, 24.5, 13.5)           # window: centre xb, yb, width, height (the panel's dark area + margin)
HOLES = [(2.85, 1.55), (26.35, 1.55), (2.85, 25.4), (26.35, 25.4)]  # slotted mounting holes, about 3.4 x 1.9
HEADER_XB, HEADER_YB = 14.24, 1.36        # 4 pins at 2.54 along x, centre
HEADER_BACK = 2.5                          # header plastic on the back
PIN_OUT = 6.0                              # pins beyond the plastic
FPC = (7.6, 20.4)                          # the flex folds round the bottom edge here (xb range)

# --- case ---
CLEAR = 0.2                                # board to wall, each side
WALL = 1.6
FRONT_T = 1.2                              # front plate
GLASS_GAP = 0.2                            # glass to the front plate
POST_D = 3.0                               # front posts on the hole pads (clear of the glass)
PEG_D, PEG_L = 1.5, 2.2                    # through the 1.9 wide slots, into the lid posts
BACK_ROOM = HEADER_BACK + 0.3              # behind the board: header plastic + clearance
LID_T = 1.2
LID_FIT = 0.08                             # lid to shell opening, each side (press fit)
LID_POST_D = 3.4
PEG_HOLE = 1.8
DUPONT = (11.2, 3.4)                       # slot for a 4-pin Dupont housing (10.2 x 2.5)
WIN_CHAMFER = 0.8
FPC_RELIEF = 1.0                           # extra room in the bottom wall for the flex fold

Z_FRONT_IN = GLASS_T + GLASS_GAP           # 1.7: front plate inner face
Z_TOP = Z_FRONT_IN + FRONT_T               # 2.9
Z_LID_IN = -PCB_T - BACK_ROOM              # -4.0
Z_BACK = Z_LID_IN - LID_T                  # -5.2
IN_X = BOARD_W / 2 + CLEAR                 # inner half sizes
IN_Y = BOARD_H / 2 + CLEAR
OUT_X, OUT_Y = IN_X + WALL, IN_Y + WALL


def board_xy(xb: float, yb: float) -> tuple[float, float]:
    return xb - BOARD_W / 2, BOARD_H / 2 - yb


def box(x0, x1, y0, y1, z0, z1) -> bd.Part:
    return bd.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * bd.Box(x1 - x0, y1 - y0, z1 - z0)


def cyl(d, z0, z1, x=0.0, y=0.0) -> bd.Part:
    return bd.Pos(x, y, (z0 + z1) / 2) * bd.Cylinder(d / 2, z1 - z0)


def rbox(hx, hy, z0, z1, r) -> bd.Part:
    b = box(-hx, hx, -hy, hy, z0, z1)
    return bd.fillet(b.edges().filter_by(bd.Axis.Z), r)


def window() -> bd.Part:
    xc, yc = board_xy(VIEW[0], VIEW[1])
    w, h = VIEW[2], VIEW[3]
    straight = bd.Pos(xc, yc, (Z_FRONT_IN - 0.1 + Z_TOP - WIN_CHAMFER) / 2) * bd.Box(w, h, Z_TOP - WIN_CHAMFER - Z_FRONT_IN + 0.1)
    c = WIN_CHAMFER + 0.01
    flare = bd.loft([bd.Plane.XY.offset(Z_TOP - WIN_CHAMFER) * bd.Pos(xc, yc) * bd.Rectangle(w, h),
                     bd.Plane.XY.offset(Z_TOP + 0.01) * bd.Pos(xc, yc) * bd.Rectangle(w + 2 * c, h + 2 * c)])
    return straight + flare


def shell() -> bd.Part:
    body = rbox(OUT_X, OUT_Y, Z_BACK, Z_TOP, 1.5) - rbox(IN_X, IN_Y, Z_BACK - 0.1, Z_FRONT_IN, 0.4)
    for xb, yb in HOLES:
        x, y = board_xy(xb, yb)
        body += cyl(POST_D, 0.0, Z_FRONT_IN + 0.01, x, y) + cyl(PEG_D, -PEG_L, 0.01, x, y)
    xa, _ = board_xy(FPC[0], 0)
    xc, _ = board_xy(FPC[1], 0)
    tools = [window(), box(xa, xc, -IN_Y - FPC_RELIEF, -IN_Y + 0.1, -PCB_T - 1.0, Z_FRONT_IN)]
    part = body - bd.Compound(tools)
    part.label = "oled_shell"
    return part


def lid() -> bd.Part:
    hx, hy = IN_X - LID_FIT, IN_Y - LID_FIT
    body = rbox(hx, hy, Z_BACK, Z_LID_IN, 0.4 - LID_FIT)
    tools = []
    for xb, yb in HOLES:
        x, y = board_xy(xb, yb)
        body += cyl(LID_POST_D, Z_LID_IN - 0.01, -PCB_T, x, y)
        tools.append(cyl(PEG_HOLE, -PEG_L - 0.4, -PCB_T + 0.1, x, y))     # peg tip + 0.4
    xh, yh = board_xy(HEADER_XB, HEADER_YB)
    tools.append(box(xh - DUPONT[0] / 2, xh + DUPONT[0] / 2, yh - DUPONT[1] / 2, yh + DUPONT[1] / 2, Z_BACK - 0.1, Z_LID_IN + 0.1))
    part = body - bd.Compound(tools)
    part.label = "oled_lid"
    return part


def module_standin() -> bd.Compound:
    """Not printed: the module for the checks and pictures."""
    parts = []

    def add(shape, label, color):
        shape.label, shape.color = label, bd.Color(color)
        parts.append(shape)

    pcb = box(-BOARD_W / 2, BOARD_W / 2, -BOARD_H / 2, BOARD_H / 2, -PCB_T, 0.0)
    for xb, yb in HOLES:
        x, y = board_xy(xb, yb)
        pcb -= box(x - 1.7, x + 1.7, y - 0.95, y + 0.95, -PCB_T - 0.1, 0.1)  # slot 3.4 x 1.9
    add(pcb, "board", "#1f5fa8")
    (xa, ya), (xc, yc) = board_xy(GLASS[0], GLASS[2]), board_xy(GLASS[1], GLASS[3])
    add(box(xa, xc, yc, ya, 0.0, GLASS_T), "glass", "#202028")
    xa, _ = board_xy(FPC[0], 0)
    xc, _ = board_xy(FPC[1], 0)
    add(box(xa, xc, -BOARD_H / 2 - 0.5, -BOARD_H / 2 + 0.3, -PCB_T - 0.2, 0.2), "flex fold", "#c88a2a")
    xh, yh = board_xy(HEADER_XB, HEADER_YB)
    add(box(xh - 5.08, xh + 5.08, yh - 1.27, yh + 1.27, -PCB_T - HEADER_BACK, -PCB_T), "header", "#202020")
    for i in range(4):
        x = xh + (i - 1.5) * 2.54
        add(box(x - 0.32, x + 0.32, yh - 0.32, yh + 0.32, -PCB_T - HEADER_BACK - PIN_OUT, 0.5), "header pin", "gold")
    return bd.Compound(children=parts, label="OLED module (not printed)")


@step(out="../STEP/oled_shell.step")
def oled_shell():
    return bd.Rot(180, 0, 0) * shell()                 # print pose: front plate down


@step(out="../STEP/oled_lid.step")
def oled_lid():
    return bd.Pos(0, 0, -Z_BACK) * lid()               # print pose: outer face down, posts up


@step(out="../STEP/oled_case_assembly.step")
def oled_case_assembly():
    s, l = shell(), lid()
    s.color, l.color = bd.Color("#e8e8e8"), bd.Color("#5a6470")
    return bd.Compound(children=[s, l, module_standin()], label="oled_case")


@step(out="../STEP/oled_case_exploded.step")
def oled_case_exploded():
    s, l = bd.Pos(0, 0, 14) * shell(), bd.Pos(0, 0, -16) * lid()
    s.label, l.label = "oled_shell", "oled_lid"
    s.color, l.color = bd.Color("#e8e8e8"), bd.Color("#5a6470")
    return bd.Compound(children=[s, l, module_standin()], label="oled_case_exploded")


if __name__ == "__main__":
    oled_shell()
    oled_lid()
    oled_case_assembly()
    oled_case_exploded()
