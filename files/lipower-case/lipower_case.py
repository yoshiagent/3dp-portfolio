"""LEGO Technic case for the LipProtect lithium charging power module (52 x 18 mm board,
https://yoshiagent.github.io/myProducts/PowerModule/LiPowerCharge.html).

Two printed parts, both 9 x 4 Technic units in plan (71.4 x 31.4):
  cover  1 unit (7.8): over the component (front) side. Alone it is the breadboard version: the board stays on
         the breadboard and the cover sits over it, located by the pins that come through it.
  base   2 units (15.8): holds the board by its edge in a rectangular pocket (the board's front flush with the
         base top, the cover clamps it); the 8 power-rail pins (JP1, JP2) hang free in the 10 mm deep room under it.
         Technic holes also through the floor (plain). Cover + base = 3 units (23.6), joined by 2L pins in the vertical holes.
Open to the outside (user's request 2026-11-29): micro USB (through the top-edge wall), the battery connector BT1
(vertical, the plug goes in from the front: an opening in the cover top), the two slide switches' levers (slots in
the cover), J2 (motor output header, a socket-sized opening), the three LEDs (5V, CHRG, STBY: windows). J4's pins
pass through small holes; J3 (4-pin jumper header, not used) gets an opening through the cover so it never bears on
it. The JP2 / JP1 power-rail pins stand only out of the back (their holes are in the base, none in the cover).

Print files: src/print_plate.py writes watertight meshes (3MF/lipower_case_plate.3mf, 3MF/lipower_cover_print.3mf).
Coordinates: x along the board (board centre x = 0), y across it (+y = the board's top edge, USB side),
z = 0 on the board's front surface, front up. The board sits against the +y wall (2.0 thick, no Technic holes);
Technic holes are in the -y wall (11.2 thick) and the two end walls (9.6). Board positions come from the layout
drawing (52 x 18) and the photos; heights from the user's side photo (2026-11-29): switch bodies 6 mm on the
front, power-rail pins 10 mm out of the back (with a 2.5 mm plastic spacer). Everything is in the PARAMS below.
"""
from __future__ import annotations

from pathlib import Path

from cadgen import build123d as bd
from cadgen import step

HERE = Path(__file__).resolve().parent

# --- Technic ---
PITCH = 8.0
PIN_D, CB_D, CB_DEPTH = 4.94, 6.2, 0.8
HALF_X, HALF_Y = 35.7, 15.7            # 9 x 4 units
COVER_H, BASE_H = 7.8, 15.8            # 1 and 2 units

# --- board (LipProtect Module v1.0) ---
BOARD_L, BOARD_W, PCB_T = 52.0, 18.0, 1.6
CLEAR = 0.1                             # board to wall, each side
WALL_USB = 2.0                          # +y wall (USB / battery side)
BOARD_TOP_Y = HALF_Y - WALL_USB - CLEAR  # 13.6: the board's top edge
BOARD_YC = BOARD_TOP_Y - BOARD_W / 2     # 4.6


def board_xy(xb: float, yb: float) -> tuple[float, float]:
    """Board coordinates (mm from the left end and from the top edge, as on the layout) -> case coordinates."""
    return xb - BOARD_L / 2, BOARD_TOP_Y - yb


FRONT_ROOM = 6.0 + 0.3                  # switch bodies 6 mm (user's photo) + clearance
BACK_ROOM = 10.0                        # power-rail pins 10 mm out of the back (user's photo)
SPACER = 2.5                            # their plastic spacer on the back
TOP_T = COVER_H - FRONT_ROOM            # 1.5: cover top plate

# openings, board coordinates (from the layout drawing / photos)
USB = dict(xb=10.8, w=12.0, z0=-3.5, z1=5.5)          # micro USB J1 at the top edge; plug overmold room
BAT = (40.75, 48.25, -0.5, 5.2, 7.0)                   # battery connector BT1: vertical 2-pin (plug from the front),
                                                       # xb0, xb1, yb0, yb1 (overhangs the top edge ~0.5), height
BAT_CLEAR = 0.4                                        # its opening in the cover top, each side
J3 = (48.0, 53.5, 0.0, 10.4, 8.5)                      # 4-pin jumper header (not used): envelope incl. the jumper,
                                                       # which may stand up or stick ~1.5 past the board's right end
LEDS = [(3.4, 2.2), (17.8, 2.1), (23.2, 2.1)]          # 5V, CHRG, STBY
LED_D = 3.0
SWITCHES = [(6.0, 16.0), (35.3, 45.1)]                 # S2, S1: lever travel along x (board x range), 1 mm in from the body ends
SW_YB, SW_W = 14.2, 4.2                                # lever slot centre (from the top edge) and width
J2 = (22.7, 12.5)                                      # motor output header, 2 pins along x
J4 = (29.3, 12.5)                                      # 3.3 V header (pins only pass through)
HEADER_OPEN = (6.0, 3.6)                               # J2 opening: a Dupont socket fits in
PIN_HOLE = 1.4                                         # holes for pins that only pass through
RAIL_COLS = [1.87, 4.41, 47.59, 50.13]                 # JP2 / JP1 columns: 48.26 (19 x 2.54) outer to outer
RAIL_ROWS = [13.3, 15.84]
LEDGE = 1.0                                            # base pocket: the board rests on a ledge this wide
SPACER_CLEAR = 0.3                                     # notches round the rail pins' spacers (the pins hang free)

# Technic holes
END_ROWS = [-12.0, -4.0, 4.0, 12.0]                    # vertical and end-face holes at x = +-32
SIDE_COLS = [-24.0, -16.0, -8.0, 0.0, 8.0, 16.0, 24.0]  # vertical holes (y = -12) and -y face holes
FLOOR_ROWS = [-4.0, 4.0, 12.0]                         # extra holes through the base floor (no counterbore)
FLOOR_PIN_ROOM = 4.3                                   # clear above the floor for the half of a pin that sticks up
FLOOR_RELIEF_D = 5.8                                   # that room's width: the half-collar pin's 5.1 snap lips pass


def box(x0, x1, y0, y1, z0, z1) -> bd.Part:
    return bd.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * bd.Box(x1 - x0, y1 - y0, z1 - z0)


def cyl(r, z0, z1, x=0.0, y=0.0) -> bd.Part:
    return bd.Pos(x, y, (z0 + z1) / 2) * bd.Cylinder(r, z1 - z0)


def vhole(x, y, z0, z1) -> bd.Part:
    """Vertical pin hole with counterbores at both ends."""
    return (cyl(PIN_D / 2, z0 - 0.1, z1 + 0.1, x, y) + cyl(CB_D / 2, z0 - 0.1, z0 + CB_DEPTH + 0.02, x, y)
            + cyl(CB_D / 2, z1 - CB_DEPTH - 0.02, z1 + 0.1, x, y))


def side_hole(p, d, depth=8.4) -> bd.Part:
    """Horizontal pin hole from face point p along unit vector d (x or y), one pin deep, counterbored."""
    tool = cyl(PIN_D / 2, -0.1, depth) + cyl(CB_D / 2, -0.1, CB_DEPTH + 0.02)
    xdir = (0, 0, 1)
    return bd.Location(bd.Plane(origin=p, x_dir=xdir, z_dir=d)) * tool


def outline(z0, z1) -> bd.Part:
    body = box(-HALF_X, HALF_X, -HALF_Y, HALF_Y, z0, z1)
    return bd.fillet(body.edges().filter_by(bd.Axis.Z), 3.7)


def technic_holes(z0, z1) -> list[bd.Part]:
    """Vertical holes through the part (z0..z1) and horizontal holes one per unit of height."""
    tools = [vhole(s * 32.0, y, z0, z1) for s in (1, -1) for y in END_ROWS]
    tools += [vhole(x, -12.0, z0, z1) for x in SIDE_COLS]
    n = round((z1 - z0 + 0.2) / PITCH)
    for k in range(n):
        z = z0 + 3.9 + k * PITCH
        tools += [side_hole((s * HALF_X, y, z), (-s, 0, 0)) for s in (1, -1) for y in END_ROWS]
        tools += [side_hole((x, -HALF_Y, z), (0, 1, 0)) for x in SIDE_COLS]
    return tools


def cavity(z0, z1) -> bd.Part:
    """Room for the board and its parts: the board outline plus clearance."""
    return box(-BOARD_L / 2 - CLEAR, BOARD_L / 2 + CLEAR, BOARD_TOP_Y - BOARD_W - CLEAR, BOARD_TOP_Y + CLEAR, z0, z1)


def edge_openings(z_lo, z_hi, y_from=BOARD_TOP_Y - 1.0) -> list[bd.Part]:
    """USB opening through the +y wall, clipped to this part's height (from y_from outwards)."""
    out = []
    for o in (USB,):
        x, _ = board_xy(o["xb"], 0)
        z0, z1 = max(o["z0"], z_lo - 0.1), min(o["z1"], z_hi + 0.1)
        if z1 > z0:
            out.append(box(x - o["w"] / 2, x + o["w"] / 2, y_from, HALF_Y + 1.0, z0, z1))
    return out


def cover() -> bd.Part:
    """Front cover, z 0 .. 7.8: room for the parts up to 6.3, a 1.5 top plate with the openings."""
    body = outline(0.0, COVER_H) - cavity(-0.1, FRONT_ROOM)
    tools = technic_holes(0.0, COVER_H) + edge_openings(0.0, COVER_H)
    zt0, zt1 = FRONT_ROOM - 0.1, COVER_H + 0.1
    for xb, yb in LEDS:
        tools.append(cyl(LED_D / 2, zt0, zt1, *board_xy(xb, yb)))
    for x0, x1 in SWITCHES:
        (xa, y), (xc, _) = board_xy(x0, SW_YB), board_xy(x1, SW_YB)
        tools.append(box(xa, xc, y - SW_W / 2, y + SW_W / 2, zt0, zt1))
    x, y = board_xy(*J2)
    tools.append(box(x - HEADER_OPEN[0] / 2, x + HEADER_OPEN[0] / 2, y - HEADER_OPEN[1] / 2, y + HEADER_OPEN[1] / 2,
                     zt0, zt1))
    for dx in (-1.27, 1.27):
        x, y = board_xy(J4[0] + dx, J4[1])
        tools.append(cyl(PIN_HOLE / 2, zt0, zt1, x, y))
    # BT1 (battery plug goes in from the front) and J3 (kept clear): open through the cover, room cut into the walls
    (xa, ya), (xc, yc) = board_xy(BAT[0] - BAT_CLEAR, BAT[2] - BAT_CLEAR), board_xy(BAT[1] + BAT_CLEAR, BAT[3] + BAT_CLEAR)
    tools.append(box(xa, xc, yc, ya, -0.1, zt1))
    (xa, ya), (xc, yc) = board_xy(J3[0] - 0.3, J3[2]), board_xy(J3[1] + 0.3, J3[3] + 0.3)
    tools.append(box(xa, xc, yc, ya, -0.1, zt1))
    part = body - bd.Compound(tools)
    part.label = "lipower_cover"
    return part


def base() -> bd.Part:
    """Base, z -15.8 .. 0: holds the board by its edge in a rectangular pocket (board front flush with the base top),
    the back side and the free-hanging power-rail pins in a 10 mm deep room, Technic holes through the floor."""
    zb = -BASE_H
    floor_top = -PCB_T - BACK_ROOM - 0.4               # pin tips 10 mm under the back, 0.4 clear
    x0, x1 = -BOARD_L / 2 + LEDGE, BOARD_L / 2 - LEDGE
    y0, y1 = BOARD_TOP_Y - BOARD_W + LEDGE, BOARD_TOP_Y - LEDGE
    body = outline(zb, 0.0) - cavity(-PCB_T, 0.1) - box(x0, x1, y0, y1, floor_top, -PCB_T + 0.01)
    tools = technic_holes(zb, 0.0) + edge_openings(zb, 0.0, BOARD_TOP_Y + CLEAR)   # the ledge stays under the board
    for cols in (RAIL_COLS[:2], RAIL_COLS[2:]):         # the pins' plastic spacers stand off the ledge: notches
        (xa, ya), (xc, yc) = board_xy(cols[0], RAIL_ROWS[0]), board_xy(cols[1], RAIL_ROWS[1])
        m = 1.27 + SPACER_CLEAR
        tools.append(box(min(xa, xc) - m, max(xa, xc) + m, min(ya, yc) - m, max(ya, yc) + m, floor_top, -PCB_T + 0.01))
    for x in SIDE_COLS:                                 # floor holes, plain; room above for the pin's other half
        for y in FLOOR_ROWS:
            tools.append(cyl(PIN_D / 2, zb - 0.1, floor_top + 0.01, x, y))
            tools.append(cyl(FLOOR_RELIEF_D / 2, floor_top, floor_top + FLOOR_PIN_ROOM, x, y))
    part = body - bd.Compound(tools)
    part.label = "lipower_base"
    return part


def board_standin() -> bd.Compound:
    """Not printed: the module for the checks and pictures (board, switch bodies and levers, connectors, pins)."""
    parts = []
    pcb = box(-BOARD_L / 2, BOARD_L / 2, BOARD_TOP_Y - BOARD_W, BOARD_TOP_Y, -PCB_T, 0.0)
    pcb.label, pcb.color = "board", bd.Color("#1f5fa8")
    parts.append(pcb)

    def add(shape, label, color):
        shape.label, shape.color = label, bd.Color(color)
        parts.append(shape)

    for (x0, x1), name in zip(((5.0, 17.0), (34.3, 46.1)), ("S2", "S1")):
        (xa, ya), (xc, yc) = board_xy(x0, 11.1), board_xy(x1, 17.3)
        add(box(xa, xc, yc, ya, 0.0, 6.0), f"{name} body", "silver")
        xm = (xa + xc) / 2 - 2.5
        add(box(xm - 1.9, xm + 1.9, (ya + yc) / 2 - 1.2, (ya + yc) / 2 + 1.2, 6.0, 11.7), f"{name} lever", "#202020")
    xu, _ = board_xy(10.8, 0)
    add(box(xu - 3.8, xu + 3.8, BOARD_TOP_Y - 4.6, BOARD_TOP_Y + 1.4, 0.0, 2.6), "micro USB", "silver")
    (xa, ya), (xc, yc) = board_xy(BAT[0], BAT[2]), board_xy(BAT[1], BAT[3])
    add(box(xa, xc, yc, ya, 0.0, BAT[4]), "battery connector", "white")
    (xa, ya), (xc, yc) = board_xy(J3[0], J3[2]), board_xy(J3[1], J3[3])
    add(box(xa, xc, yc, ya, 0.0, J3[4]), "J3 header + jumper (envelope)", "#d4a017")
    for (xb, yb), name in ((J2, "J2"), (J4, "J4")):
        x, y = board_xy(xb, yb)
        add(box(x - 2.54, x + 2.54, y - 1.27, y + 1.27, 0.0, 2.5), f"{name} header", "#202020")
        for dx in (-1.27, 1.27):
            add(box(x + dx - 0.32, x + dx + 0.32, y - 0.32, y + 0.32, -3.0, 8.3), f"{name} pin {dx:+.2f}", "gold")
    for cols, name in ((RAIL_COLS[:2], "JP2"), (RAIL_COLS[2:], "JP1")):
        (xa, ya), (xc, yc) = board_xy(cols[0], RAIL_ROWS[0]), board_xy(cols[1], RAIL_ROWS[1])
        add(box(min(xa, xc) - 1.27, max(xa, xc) + 1.27, min(ya, yc) - 1.27, max(ya, yc) + 1.27,
                -PCB_T - SPACER, -PCB_T), f"{name} spacer", "#202020")
        for xb in cols:
            for yb in RAIL_ROWS:
                x, y = board_xy(xb, yb)
                add(box(x - 0.32, x + 0.32, y - 0.32, y + 0.32, -PCB_T - BACK_ROOM, 1.5), f"{name} pin", "gold")
    for (xb, yb), c in zip(LEDS, ("lime", "red", "deepskyblue")):
        x, y = board_xy(xb, yb)
        add(box(x - 1.0, x + 1.0, y - 0.6, y + 0.6, 0.0, 0.8), "LED", c)
    return bd.Compound(children=parts, label="LipProtect module (not printed)")


@step(out="../STEP/lipower_cover.step")
def lipower_cover():
    return bd.Rot(180, 0, 0) * cover()           # print pose: top plate down


@step(out="../STEP/lipower_base.step")
def lipower_base():
    return bd.Pos(0, 0, BASE_H) * base()          # print pose: floor down


@step(out="../STEP/lipower_case_assembly.step")
def lipower_case_assembly():
    c, b = cover(), base()
    c.color, b.color = bd.Color("#e8e8e8"), bd.Color("#5a6470")
    return bd.Compound(children=[c, b, board_standin()], label="lipower_case")


@step(out="../STEP/lipower_case_exploded.step")
def lipower_case_exploded():
    c, b = bd.Pos(0, 0, 25) * cover(), bd.Pos(0, 0, -20) * base()
    c.label, b.label = "lipower_cover", "lipower_base"
    c.color, b.color = bd.Color("#e8e8e8"), bd.Color("#5a6470")
    return bd.Compound(children=[c, b, board_standin()], label="lipower_case_exploded")


if __name__ == "__main__":
    lipower_cover()
    lipower_base()
    lipower_case_assembly()
    lipower_case_exploded()
