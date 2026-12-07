"""Plain case for a 0.96" I2C OLED module (SSD1306 type, VCC/GND/SCL/SDA), user's request 2026-12-07.
Board 28.9 wide x 27.2 high (user's measurement); everything else from the photos oled_1.jpg (back) and
oled_2.jpg (front), about 53 px/mm, and typical values for this module where the photos can't tell (thickness).

Two printed parts, no hardware:
  shell  front plate with the display window, walls all round; the board sits on 4 posts at its mounting holes,
         2 rounded-rect pegs (diagonal corners) go through the slotted holes and locate it; a pry notch in each
         side wall at the back edge
  lid    plate that presses into the shell's back opening (lead-in chamfer); 2 posts at the other diagonal clamp
         the board from behind, a slot lets a 4-pin Dupont plug onto the header pins (straight, out of the back)

Rev 3: lid posts at all 4 corners (2 on the board back, 2 on the peg tips); press fit was too loose ->
45 deg snap ridges on the lid edge into a groove round the shell's inside, pry notches still work to open it.
Rev 2 (2026-12-07, after the first print): case 1 mm shallower (header plastic about level with the back),
1.5 mm round pegs on all 4 posts broke -> 2 stronger 2.8 x 1.5 pegs, lid no longer has to find the pegs, pry notches.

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
PEG_HOLES = (0, 3)                         # 2 pegs at diagonal corners (top-left, bottom-right)
PEG_POST = (3.8, 2.4, 0.8)                 # under a peg: rounded-rect post w, h, corner r (on the pad)
PEG = (2.8, 1.5, 0.5)                      # peg w, h, corner r: fills the 3.4 x 1.9 slot with 0.3 / 0.2 a side
PEG_L, PEG_TIP = PCB_T + 0.5, 0.3          # through the board + 0.5; chamfered tip
BACK_ROOM = 1.8                            # behind the board (rev 2: 1 mm less, header plastic reaches the lid face)
LID_T = 1.2
LID_FIT = 0.08                             # lid to shell opening, each side (press fit)
LID_LEADIN = 0.4                           # chamfer round the lid's leading edge
LID_POST_D = 3.4                           # lid posts at all 4 corners: on the board back, or on the peg tips
SNAP_OUT, SNAP_Z = 0.3, -3.55              # rev 3: 45 deg ridges on the lid edge stand out 0.3, centred at z
GROOVE = 0.4                               # groove in the shell walls: depth past the opening (ridge peak + 0.18)
# ridge segments on the lid edge: (side, from, to); side x- / x+ run along y, y- / y+ run along x
SNAP_SEGS = [("x-", -10.0, -3.5), ("x-", 3.5, 10.0), ("x+", -10.0, -3.5), ("x+", 3.5, 10.0),
             ("y-", -8.0, 8.0), ("y+", -12.0, -7.0), ("y+", 6.5, 11.5)]
DUPONT = (11.2, 3.4)                       # slot for a 4-pin Dupont housing (10.2 x 2.5); header plastic sits in it
PRY = (6.0, 0.8)                           # notch in both side walls: length along y, gap above the lid's inner face
WIN_CHAMFER = 0.8
FPC_RELIEF = 1.0                           # extra room in the bottom wall for the flex fold

Z_FRONT_IN = GLASS_T + GLASS_GAP           # 1.7: front plate inner face
Z_TOP = Z_FRONT_IN + FRONT_T               # 2.9
Z_LID_IN = -PCB_T - BACK_ROOM              # -3.0
Z_BACK = Z_LID_IN - LID_T                  # -4.2 (header plastic ends at -3.7)
IN_X = BOARD_W / 2 + CLEAR                 # inner half sizes
IN_Y = BOARD_H / 2 + CLEAR
OUT_X, OUT_Y = IN_X + WALL, IN_Y + WALL


def board_xy(xb: float, yb: float) -> tuple[float, float]:
    return xb - BOARD_W / 2, BOARD_H / 2 - yb


def box(x0, x1, y0, y1, z0, z1) -> bd.Part:
    return bd.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * bd.Box(x1 - x0, y1 - y0, z1 - z0)


def cyl(d, z0, z1, x=0.0, y=0.0) -> bd.Part:
    return bd.Pos(x, y, (z0 + z1) / 2) * bd.Cylinder(d / 2, z1 - z0)


def rbox(hx, hy, z0, z1, r, x=0.0, y=0.0) -> bd.Part:
    b = box(x - hx, x + hx, y - hy, y + hy, z0, z1)
    return bd.fillet(b.edges().filter_by(bd.Axis.Z), r)


def rrect_loft(x, y, z0, w0, h0, r0, z1, w1, h1, r1) -> bd.Part:
    """Rounded rectangle at z0 lofted to another at z1 (chamfers, lead-ins)."""
    return bd.loft([bd.Plane.XY.offset(z0) * bd.Pos(x, y) * bd.RectangleRounded(w0, h0, r0),
                    bd.Plane.XY.offset(z1) * bd.Pos(x, y) * bd.RectangleRounded(w1, h1, r1)])


def peg(x, y) -> bd.Part:
    """Rounded-rect peg below the board's front face (z = 0), tip chamfered."""
    w, h, r = PEG
    t = PEG_TIP
    body = rbox(w / 2, h / 2, -PEG_L + t, 0.01, r, x, y)
    return body + rrect_loft(x, y, -PEG_L + t + 0.01, w, h, r, -PEG_L, w - 2 * t, h - 2 * t, r - t)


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
    for i, (xb, yb) in enumerate(HOLES):
        x, y = board_xy(xb, yb)
        if i in PEG_HOLES:
            w, h, r = PEG_POST
            body += rbox(w / 2, h / 2, 0.0, Z_FRONT_IN + 0.01, r, x, y) + peg(x, y)
        else:
            body += cyl(POST_D, 0.0, Z_FRONT_IN + 0.01, x, y)
    xa, _ = board_xy(FPC[0], 0)
    xc, _ = board_xy(FPC[1], 0)
    tools = [window(), box(xa, xc, -IN_Y - FPC_RELIEF, -IN_Y + 0.1, -PCB_T - 1.0, Z_FRONT_IN)]
    for sx in (-1, 1):                                                       # pry notches, both sides
        x0, x1 = sorted((sx * (IN_X - 0.1), sx * (OUT_X + 0.1)))
        tools.append(box(x0, x1, -PRY[0] / 2, PRY[0] / 2,
                         Z_BACK - 0.1, Z_LID_IN + PRY[1]))
    tools.append(rbox(IN_X + GROOVE, IN_Y + GROOVE, SNAP_Z - SNAP_OUT - 0.05, SNAP_Z + SNAP_OUT + 0.05,
                      0.4 + GROOVE))                                         # snap groove all round
    part = body - bd.Compound(tools)
    part.label = "oled_shell"
    return part


def lid() -> bd.Part:
    hx, hy, r, c = IN_X - LID_FIT, IN_Y - LID_FIT, 0.4 - LID_FIT, LID_LEADIN
    body = rbox(hx, hy, Z_BACK, Z_LID_IN - c, r)
    body += rrect_loft(0, 0, Z_LID_IN - c - 0.01, 2 * hx, 2 * hy, r, Z_LID_IN, 2 * (hx - c), 2 * (hy - c), 0.1)
    tools = []
    for i, (xb, yb) in enumerate(HOLES):
        x, y = board_xy(xb, yb)
        top = -PEG_L if i in PEG_HOLES else -PCB_T                           # peg tip / board back
        body += cyl(LID_POST_D, Z_LID_IN - 0.01, top, x, y)
    a = SNAP_OUT * 2 ** 0.5                                                  # square bar turned 45 deg
    for side, u0, u1 in SNAP_SEGS:
        L, u = u1 - u0, (u0 + u1) / 2
        if side[0] == "x":
            x = (hx if side[1] == "+" else -hx)
            body += bd.Pos(x, u, SNAP_Z) * bd.Rot(0, 45, 0) * bd.Box(a, L, a)
        else:
            y = (hy if side[1] == "+" else -hy)
            body += bd.Pos(u, y, SNAP_Z) * bd.Rot(45, 0, 0) * bd.Box(L, a, a)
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
