"""Plain case for a 0.96" I2C OLED module (SSD1306 type, VCC/GND/SCL/SDA), user's request 2026-12-07.
Board 28.9 wide x 27.2 high (user's measurement); everything else from the photos oled_1.jpg (back) and
oled_2.jpg (front), about 53 px/mm, and typical values for this module where the photos can't tell (thickness).

Two printed parts, no hardware:
  shell  front plate with the display window, walls all round; the board sits on 4 posts at its mounting holes,
         2 rounded-rect pegs (diagonal corners) go through the slotted holes and locate it; a pry notch in each
         side wall at the back edge
  lid    plate that presses into the shell's back opening (lead-in chamfer); 2 posts at the other diagonal clamp
         the board from behind, a slot lets a 4-pin Dupont plug onto the header pins (straight, out of the back)

Rev 6: the top shell peg (top-left) was too tight -> its two wall-side faces (top and outer) 0.05 in (PEG_TRIM).
Rev 5: the lid's other diagonal gets rounded-rect posts with 2.7 x 1.4 pegs that go up into the board's slots.
Rev 4: lid posts 0.2 shorter, Dupont slot 1 mm taller; ridges were too loose -> a flexible arm with a hook on each
side of the lid snaps into a closed window in each side wall (push the hooks in through the windows to open).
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
PEG_TRIM = {0: (0.05, 0.05)}               # rev 6: hole index -> (outer side, top/bottom side) moved in, wall-facing faces only
BACK_ROOM = 1.8                            # behind the board (rev 2: 1 mm less, header plastic reaches the lid face)
LID_T = 1.2
LID_FIT = 0.08                             # lid to shell opening, each side (press fit)
LID_LEADIN = 0.4                           # chamfer round the lid's leading edge
LID_POST_D = 3.4                           # lid posts at all 4 corners: on the board back, or on the peg tips
LID_PEG_POST = (3.6, 2.2, 0.7)             # rev 5: lid posts at the non-peg corners, rounded rect like the shell's, a bit smaller
LID_PEG = (2.7, 1.4, 0.5)                  # lid pegs up into those slots from behind (shell peg 2.8 x 1.5), tip chamfered
LID_PEG_TOP = -0.2                         # peg tip stays 0.2 under the board front (shell front post sits there)
POST_GAP = 0.2                             # rev 4: lid posts 0.2 short of the board back / peg tips
# rev 4 snap: a cantilever arm cut into each side of the lid (in-plane, bends inward into its slot) carries a hook
# that springs into a closed window in the shell's side wall.  Arm root ARM_Y0, free end ARM_Y1 (same on both sides).
ARM_Y0, ARM_Y1, ARM_W, ARM_SLOT = -9.0, 2.5, 1.2, 0.6
HOOK_Y = (-0.5, 2.5)                       # hook block along the arm's free end
HOOK_OUT = 0.5                             # hook stands past the lid edge (0.42 into the wall, slot lets it bend 0.6)
HOOK_Z = (-2.9, -2.6, -2.0)                # flat catch face, top of the vertical tip, top of the 50 deg lead-in
WINDOW_Y, WINDOW_Z = (-1.0, 3.0), (-2.95, -1.5)   # closed window through each side wall
DUPONT = (11.2, 3.4)                       # slot for a 4-pin Dupont housing (10.2 x 2.5); header plastic sits in it
DUPONT_DOWN = 1.0                          # rev 4: slot 1 mm taller, grown toward the board centre (top edge is open)
PRY = (5.0, 0.8, 7.0)                      # notch in both side walls: length along y, gap above the lid's inner face, centre y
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


def peg(x, y, trim=(0.0, 0.0)) -> bd.Part:
    """Rounded-rect peg below the board's front face (z = 0), tip chamfered.  trim = (tx, ty): the faces toward
    the nearest walls (outer in x, top/bottom in y) moved in by tx / ty, the other two stay."""
    w, h, r = PEG
    tx, ty = trim
    w, h = w - tx, h - ty
    x -= (1 if x > 0 else -1) * tx / 2
    y -= (1 if y > 0 else -1) * ty / 2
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
            body += rbox(w / 2, h / 2, 0.0, Z_FRONT_IN + 0.01, r, x, y) + peg(x, y, PEG_TRIM.get(i, (0.0, 0.0)))
        else:
            body += cyl(POST_D, 0.0, Z_FRONT_IN + 0.01, x, y)
    xa, _ = board_xy(FPC[0], 0)
    xc, _ = board_xy(FPC[1], 0)
    tools = [window(), box(xa, xc, -IN_Y - FPC_RELIEF, -IN_Y + 0.1, -PCB_T - 1.0, Z_FRONT_IN)]
    for sx in (-1, 1):                                                       # pry notches, both sides
        x0, x1 = sorted((sx * (IN_X - 0.1), sx * (OUT_X + 0.1)))
        tools.append(box(x0, x1, PRY[2] - PRY[0] / 2, PRY[2] + PRY[0] / 2,
                         Z_BACK - 0.1, Z_LID_IN + PRY[1]))
        tools.append(box(x0, x1, *WINDOW_Y, *WINDOW_Z))                      # closed snap window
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
        if i in PEG_HOLES:                                                   # round post, short of the shell peg tip
            body += cyl(LID_POST_D, Z_LID_IN - 0.01, -PEG_L - POST_GAP, x, y)
        else:                                                                # rounded-rect post + peg into the slot
            w, h, r = LID_PEG_POST
            top = -PCB_T - POST_GAP
            body += rbox(w / 2, h / 2, Z_LID_IN - 0.01, top, r, x, y)
            w, h, r = LID_PEG
            t = PEG_TIP
            body += rbox(w / 2, h / 2, top - 0.01, LID_PEG_TOP - t, r, x, y)
            body += rrect_loft(x, y, LID_PEG_TOP - t - 0.01, w, h, r, LID_PEG_TOP, w - 2 * t, h - 2 * t, r - t)
    arm_cut = (box(hx - ARM_W - ARM_SLOT, hx - ARM_W, ARM_Y0, ARM_Y1 + ARM_SLOT, Z_BACK - 0.1, Z_LID_IN + 0.1)
               + box(hx - ARM_W - ARM_SLOT, hx + 0.1, ARM_Y1, ARM_Y1 + ARM_SLOT, Z_BACK - 0.1, Z_LID_IN + 0.1))
    z0, z1, z2 = HOOK_Z
    tip = bd.extrude(bd.Plane.XZ * bd.Polygon((hx - 0.01, z0), (hx + HOOK_OUT, z0), (hx + HOOK_OUT, z1), (hx - 0.01, z2),
                                              align=None), amount=HOOK_Y[1] - HOOK_Y[0])
    hook = box(hx - ARM_W, hx, *HOOK_Y, Z_LID_IN - 0.5, z2) + bd.Pos(0, HOOK_Y[1], 0) * tip
    for m in (lambda q: q, lambda q: bd.mirror(q, bd.Plane.YZ)):
        body = body - m(arm_cut) + m(hook)
    xh, yh = board_xy(HEADER_XB, HEADER_YB)
    tools.append(box(xh - DUPONT[0] / 2, xh + DUPONT[0] / 2, yh - DUPONT[1] / 2 - DUPONT_DOWN, yh + DUPONT[1] / 2,
                     Z_BACK - 0.1, Z_LID_IN + 0.1))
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
