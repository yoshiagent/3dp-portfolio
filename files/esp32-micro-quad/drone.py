"""ESP32 brushed micro quadcopter: the 3D-printed parts
(plan: https://yoshiagent.github.io/MechanicalAI/drone/ , source C:/CludeHome/MechanicalAI/drone/index.html).

Page specs: X quad, wheelbase 90-100 mm (user chose 100, 2026-12-10), 8520 coreless brushed motors (8.5 x 20 mm),
55 mm props, 1S 500-600 mAh LiPo, ESP32 small board (model not chosen yet), MPU6050 (GY-521) on soft mount,
all-up weight target 60-70 g, frame about 12 g, arms with I or tube section, layer lines along the arms.

User's choices (2026-12-10):
  board mount   universal deck: M2 hole grid + strap slots (board on M2 standoffs over the IMU)
  battery       strapped under the deck (any pack up to about 45 x 30 x 10)
  extras        prop guards, landing legs, single-axis test rig, LEGO Technic holes (on the test rig only;
                the flying frame stays light)

Parts (each its own STEP in print pose, see the @step models at the end):
  drone_frame       one piece: deck 46 x 40 x 1.8, four hollow box arms (6 tall, 1.0 walls), four slit clamp tubes
                    for the 8520 motors (motor pushed in from below; a 45 deg ring at the top takes the thrust)
  prop_guard  x4    C ring (230 deg, open toward the centre) on a collar that slides over the motor tube and rests
                    on the arm top; ring at z 6..11, below the props
  landing_leg x4    snap clip around the arm + leg, foot 13 mm under the deck (battery 10 + strap + 2 clear)
  imu_cradle        GY-521 tray, stuck to the deck centre with foam tape (the soft mount)
  rig_stub    x2    test rig: clamps a deck edge (M2 screw through jaws and deck hole), holds a LEGO axle on
                    the roll (or pitch) axis at z = AXLE_Z (about the CG)
  rig_stand   x2    test rig: Technic T stand, 3L LEGO axle turns in its top hole 59.9 above the table

Coordinates (flight): origin = deck centre on its underside, +x front, +z up; motors M1..M4 at 45, 135, 225, 315 deg.
Values marked ASSUMED are not on the page and must be checked on the real parts.
"""
from __future__ import annotations

import math

from cadgen import build123d as bd
from cadgen import step

# ---------------- page / user values ----------------
WHEELBASE = 100.0                     # user, 2026-12-10
R_MOTOR = WHEELBASE / 2
MOTOR_ANGLES = (45.0, 135.0, 225.0, 315.0)
MOTOR_D, MOTOR_L = 8.5, 20.0          # 8520
PROP_D = 55.0

# ---------------- ASSUMED, to measure ----------------
SHAFT_D, SHAFT_L = 1.0, 6.0           # shaft out of the motor top (page: 0.8 or 1 mm)
PROP_Z0, PROP_Z1 = 1.5, 5.0           # prop blade band above the motor top (hub on the shaft)
BATT = (45.0, 30.0, 10.0)             # largest pack the bay takes (l, w, h)
BATT_NOMINAL_H = 7.0                  # a typical 1S 600 mAh pouch, for the CG estimate
GY521 = (21.2, 16.4, 1.6)             # GY-521 board
ELEC_TOP = 15.5                       # highest electronics over the deck: 8 standoffs + board + ESP32 module
STANDOFF = 8.0                        # M2 standoffs: board bottom at deck top + 8 (room for the IMU)

# ---------------- frame ----------------
DECK_X, DECK_Y, DECK_T, DECK_R = 46.0, 40.0, 1.8, 6.0
ARM_H, ARM_WALL = 6.0, 1.0
ARM_S0, ARM_S1 = 24.0, 30.0           # arm root (from the centre) and end of its taper
ARM_W0, ARM_W = 10.0, 6.5             # root width, arm width from ARM_S1 out
EAR_S0, EAR_S1, EAR_W0, EAR_W1 = 20.0, 33.0, 9.5, 4.5   # deck ear under each arm root (half widths)
TUBE_ID = 8.4                         # 0.1 under the motor: the slit lets it spring open and grip
TUBE_WALL = 1.2
TUBE_OD = TUBE_ID + 2 * TUBE_WALL     # 10.8
SLIT = 0.8                            # on the tube's outer side, full height
MOTOR_TOP_Z = 17.0                    # props above the electronics (ELEC_TOP + 3)
STOP_H = 0.8                          # 45 deg ring above the motor top: takes the thrust
TUBE_TOP = MOTOR_TOP_Z + STOP_H       # 17.8
MOTOR_BOT_Z = MOTOR_TOP_Z - MOTOR_L   # -3: the motor sticks out under the frame (legs reach lower)
M2_HOLE = 2.2
GRID = 5.0
PAD = (12.5, 10.0)                    # IMU pad at the centre: no holes (foam tape)
STRAP_W, STRAP_L = 2.2, 8.5           # battery strap slots (for 8 mm strap), along x
STRAP_X0, STRAP_Y = 5.0, 17.5         # slots at x = +-(5 .. 13.5), y = +-17.5

# ---------------- prop guard ----------------
GUARD_R_IN, GUARD_T, GUARD_H = 30.5, 0.8, 5.0
GUARD_OPEN = 65.0                     # half opening toward the centre, deg
COLLAR_ID = TUBE_OD + 0.2
COLLAR_WALL, COLLAR_H = 1.2, 5.0
SPOKE_W, SPOKE_H = 1.6, 1.6
SPOKE_ANGLES = (0.0, 90.0, -90.0)     # from the outward direction

# ---------------- landing leg ----------------
LEG_S = 38.0                          # clip position along the arm (clear of the deck ear, s <= 33)
LEG_LEN = 6.0                         # clip length along the arm
CLIP_GAP = 0.1                        # each side of the arm
CLIP_WALL, CLIP_FLOOR, LIP = 1.2, 1.6, 0.6
FOOT_Z = -(BATT[2] + 1.0 + 2.0)       # -13: under the largest battery + strap, 2 clear

# ---------------- IMU cradle ----------------
FOAM_T = 1.0                          # ASSUMED double-sided foam tape
CR_FLOOR, CR_WALL, CR_CLEAR = 1.0, 1.0, 0.2

# ---------------- test rig ----------------
PITCH = 8.0
PIN_D, CB_D, CB_DEPTH = 4.94, 6.2, 0.8   # Technic pin hole (LEGO axle turns freely in it)
AXLE_CROSS, AXLE_ARM = 4.8 + 0.3, 1.8 + 0.3   # LEGO cross hole, 0.15 each side
AXLE_Z = 5.0                          # roll axis height over the deck underside (about the CG; see check)
STUB_BODY, STUB_W, JAW_DEPTH, JAW_T = 7.0, 9.0, 7.0, 1.4
JAW_GAP = DECK_T + 0.1
STAND_UNITS = 7                       # foot 7 units long
AXLE_K = 7                            # axle hole 7 units over the foot hole: z = 3.9 + 56 = 59.9


# ======================================================================
def box(x0, x1, y0, y1, z0, z1) -> bd.Part:
    return bd.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * bd.Box(x1 - x0, y1 - y0, z1 - z0)


def cyl(r, z0, z1, x=0.0, y=0.0) -> bd.Part:
    return bd.Pos(x, y, (z0 + z1) / 2) * bd.Cylinder(r, z1 - z0)


def _ccw(pts):
    area = sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(pts, pts[1:] + pts[:1]))
    return list(pts) if area > 0 else list(reversed(pts))


def prism_xy(pts, z0, z1) -> bd.Part:
    """Polygon in the xy plane extruded z0..z1 (either winding)."""
    p = bd.extrude(bd.Polygon(*_ccw(pts), align=None), amount=z1 - z0)
    return bd.Pos(0, 0, z0 - p.bounding_box().min.Z) * p


def prism_yz(pts, x0, x1) -> bd.Part:
    """Polygon given as (y, z) points extruded along x, x0..x1 (either winding)."""
    p = bd.extrude(bd.Plane.YZ * bd.Polygon(*_ccw(pts), align=None), amount=x1 - x0)
    return bd.Pos(x0 - p.bounding_box().min.X, 0, 0) * p


def motor_xy(i: int) -> tuple[float, float]:
    a = math.radians(MOTOR_ANGLES[i])
    return R_MOTOR * math.cos(a), R_MOTOR * math.sin(a)


def arm_half_width(s: float) -> float:
    if s <= ARM_S0:
        return ARM_W0 / 2
    if s >= ARM_S1:
        return ARM_W / 2
    k = (s - ARM_S0) / (ARM_S1 - ARM_S0)
    return (ARM_W0 + (ARM_W - ARM_W0) * k) / 2


def grid_holes() -> list[tuple[float, float]]:
    """M2 grid on the deck (board standoffs, rig stub screws); none on the IMU pad, by the strap slots or arms."""
    out = []
    for i in range(-4, 5):
        for j in range(-3, 4):
            x, y = i * GRID, j * GRID
            if abs(x) > DECK_X / 2 - 2.5 or abs(y) > DECK_Y / 2 - 2.5:
                continue
            if abs(x) <= PAD[0] and abs(y) <= PAD[1]:
                continue
            if STRAP_X0 - 3.5 < abs(x) < STRAP_X0 + STRAP_L + 3.5 and abs(abs(y) - STRAP_Y) < 3.5:
                continue
            s, t = (abs(x) + abs(y)) / math.sqrt(2), abs(abs(x) - abs(y)) / math.sqrt(2)
            if s > ARM_S0 - 3 and t < ARM_W0 / 2 + 2:
                continue
            out.append((x, y))
    return out


def strap_slots() -> list[tuple[float, float, float, float]]:
    return [(sx * STRAP_X0 if sx > 0 else -STRAP_X0 - STRAP_L, sx * STRAP_X0 + STRAP_L if sx > 0 else -STRAP_X0,
             sy * STRAP_Y - STRAP_W / 2, sy * STRAP_Y + STRAP_W / 2) for sx in (1, -1) for sy in (1, -1)]


# ======================================================================
def frame() -> bd.Part:
    """One-piece frame, flight pose = print pose (deck underside on the bed)."""
    deck = box(-DECK_X / 2, DECK_X / 2, -DECK_Y / 2, DECK_Y / 2, 0, DECK_T)
    deck = bd.fillet(deck.edges().filter_by(bd.Axis.Z), DECK_R)
    body = deck
    cavities, bores = [], []
    for i, ang in enumerate(MOTOR_ANGLES):
        rot = bd.Rot(0, 0, ang)
        # deck ear under the arm root: the arm sits on 9 mm of deck instead of meeting it edge to edge
        body = body + rot * prism_xy([(EAR_S0, -EAR_W0), (EAR_S1, -EAR_W1), (EAR_S1, EAR_W1), (EAR_S0, EAR_W0)],
                                     0, DECK_T)
        w0, w1 = ARM_W0 / 2, ARM_W / 2
        arm = prism_xy([(ARM_S0, -w0), (ARM_S1, -w1), (R_MOTOR, -w1), (R_MOTOR, w1), (ARM_S1, w1), (ARM_S0, w0)],
                       0, ARM_H)
        body = body + rot * arm
        c0, c1 = ARM_S0 + 2.0, R_MOTOR - TUBE_OD / 2 - 1.0
        cw0, cw1 = arm_half_width(c0) - ARM_WALL, w1 - ARM_WALL
        cav = prism_xy([(c0, -cw0), (ARM_S1 + 0.5, -cw1), (c1, -cw1), (c1, cw1), (ARM_S1 + 0.5, cw1), (c0, cw0)],
                       ARM_WALL, ARM_H - ARM_WALL)
        cavities.append(rot * cav)
        mx, my = motor_xy(i)
        body = body + cyl(TUBE_OD / 2, 0, TUBE_TOP, mx, my)
        # bore: straight up to the motor top, then a 45 deg stop ring; 0.4 entry chamfer at the bottom
        r = TUBE_ID / 2
        bore = (cyl(r, -0.1, MOTOR_TOP_Z, mx, my)
                + bd.Pos(mx, my, MOTOR_TOP_Z) * bd.Cone(r, r - STOP_H, STOP_H, align=(bd.Align.CENTER,) * 2 + (bd.Align.MIN,))
                + cyl(r - STOP_H, MOTOR_TOP_Z, TUBE_TOP + 0.1, mx, my)
                + bd.Pos(mx, my, -0.01) * bd.Cone(r + 0.4, r, 0.4, align=(bd.Align.CENTER,) * 2 + (bd.Align.MIN,)))
        slit = rot * box(R_MOTOR, R_MOTOR + TUBE_OD, -SLIT / 2, SLIT / 2, -0.1, TUBE_TOP + 0.1)
        bores += [bore, slit]
    holes = [cyl(M2_HOLE / 2, -0.1, DECK_T + 0.1, x, y) for x, y in grid_holes()]
    holes += [box(x0, x1, y0, y1, -0.1, DECK_T + 0.1) for x0, x1, y0, y1 in strap_slots()]
    part = body - bd.Compound(cavities + bores + holes)
    part.label = "drone_frame"
    return part


def prop_guard() -> bd.Part:
    """Guard for the motor on +x (build axis: outward = +x), print pose: z 0 = its underside (flight z = ARM_H)."""
    a0 = math.radians(GUARD_OPEN)
    # ring: from 180-65 ... through 0 ... to -(180-65) about the motor, i.e. open toward -x (the centre)
    span = 360.0 - 2 * GUARD_OPEN
    ring_full = cyl(GUARD_R_IN + GUARD_T, 0, GUARD_H) - cyl(GUARD_R_IN, -0.1, GUARD_H + 0.1)
    r_cut = GUARD_R_IN + GUARD_T + 2
    wedge = prism_xy([(0, 0), (-r_cut * 2, -r_cut * 2 * math.tan(a0)), (-r_cut * 2, r_cut * 2 * math.tan(a0))],
                     -0.1, GUARD_H + 0.1)
    ring = ring_full - wedge
    # rounded ring ends
    ends = []
    for sgn in (1, -1):
        ang = math.radians(180.0 - GUARD_OPEN) * sgn
        rc = GUARD_R_IN + GUARD_T / 2
        ends.append(cyl(GUARD_T / 2, 0, GUARD_H, rc * math.cos(ang), rc * math.sin(ang)))
    body = ring + bd.Compound(ends)
    body = body + cyl(COLLAR_ID / 2 + COLLAR_WALL, 0, COLLAR_H)
    for sa in SPOKE_ANGLES:
        spoke = box(COLLAR_ID / 2, GUARD_R_IN + GUARD_T / 2, -SPOKE_W / 2, SPOKE_W / 2, 0, SPOKE_H)
        body = body + bd.Rot(0, 0, sa) * spoke
    part = body - cyl(COLLAR_ID / 2, -0.1, COLLAR_H + 0.1)
    part.label = "prop_guard"
    assert abs(span - 230.0) < 1e-6
    return part


def landing_leg() -> bd.Part:
    """Snap clip + leg, build axes: x along the arm (clip centre at x = 0), y across, z as in flight
    (arm z 0..6). Print pose: lying on its side (x down) so the clip profile is in the print plane."""
    g = ARM_W / 2 + CLIP_GAP
    w = g + CLIP_WALL
    zt = ARM_H + 0.05
    pts = [(-g, zt), (-g, 0.0), (g, 0.0), (g, zt), (g - LIP, zt), (g - LIP, zt + 0.5), (w, zt + 1.4), (w, -CLIP_FLOOR),
           (2.0, -CLIP_FLOOR - 2.0), (2.0, FOOT_Z + 2.5), (4.0, FOOT_Z + 0.5), (4.0, FOOT_Z),
           (-4.0, FOOT_Z), (-4.0, FOOT_Z + 0.5), (-2.0, FOOT_Z + 2.5), (-2.0, -CLIP_FLOOR - 2.0),
           (-w, -CLIP_FLOOR), (-w, zt + 1.4), (-g + LIP, zt + 0.5), (-g + LIP, zt)]
    part = prism_yz(pts, -LEG_LEN / 2, LEG_LEN / 2)
    part.label = "landing_leg"
    return part


def imu_cradle() -> bd.Part:
    """GY-521 tray, z 0 = its underside (on foam tape on the deck). The header edge (+y) is open, a slot under it
    clears the solder joints. Two 0.3 lips on the short walls hold the board."""
    bx, by, bt = GY521
    ix, iy = bx / 2 + CR_CLEAR, by / 2 + CR_CLEAR
    ox, oy = ix + CR_WALL, iy + CR_WALL
    top = CR_FLOOR + bt + 0.6
    body = box(-ox, ox, -oy, oy, 0, top)
    body = bd.fillet(body.edges().filter_by(bd.Axis.Z), 1.0)
    body = body - box(-ix, ix, -iy, iy, CR_FLOOR, top + 0.1)
    body = body - box(-ix, ix, iy - 0.1, oy + 0.1, CR_FLOOR, top + 0.1)             # header side open
    body = body - box(-ix + 1.0, ix - 1.0, iy - 3.0, iy - 0.5, -0.1, CR_FLOOR + 0.1)  # solder joint slot
    body = body - box(-5.0, 5.0, -5.0, 3.0, -0.1, CR_FLOOR + 0.1)                   # window (lighter; MPU underside)
    for sx in (1, -1):
        lip = prism_yz([(-iy + 2, CR_FLOOR + bt + 0.05), (iy - 4, CR_FLOOR + bt + 0.05), (iy - 4, top),
                        (-iy + 2, top)], 0, 0.3)
        body = body + (bd.Pos(ix - 0.3, 0, 0) * lip if sx > 0 else bd.Pos(-ix, 0, 0) * lip)
    body.label = "imu_cradle"
    return body


def rig_stub() -> bd.Part:
    """Deck-edge axle clamp, build axes: u = +x outward from the deck edge (edge at x = 0), y along the edge, z as in
    flight (deck z 0..1.8). An M2 screw goes through the jaw slot and a deck grid hole (3 or 5 mm from the edge)."""
    zb, zt = -JAW_T, AXLE_Z + AXLE_CROSS / 2 + 1.6
    h = STUB_W / 2
    body = box(0, STUB_BODY, -h, h, zb, zt)
    body = body + box(-JAW_DEPTH, 0.01, -h, h, zb, -0.05)                       # lower jaw
    body = body + box(-JAW_DEPTH, 0.01, -h, h, JAW_GAP - 0.05, JAW_GAP - 0.05 + JAW_T)   # upper jaw
    body = body - box(-JAW_DEPTH - 0.1, 0.0, -h - 0.1, h + 0.1, -0.05, JAW_GAP - 0.05)  # deck slot (gap 1.9)
    # screw slot through both jaws: hole centres 3 .. 5 from the edge (deck grid holes sit 3 from the x edges,
    # 5 from the y edges)
    r = (M2_HOLE + 0.1) / 2
    z0, z1 = zb - 0.1, JAW_GAP + JAW_T + 0.1
    body = body - (box(-5.0, -3.0, -r, r, z0, z1) + cyl(r, z0, z1, -5.0, 0) + cyl(r, z0, z1, -3.0, 0))
    # LEGO cross hole along x
    cross = (box(-0.1, STUB_BODY + 0.1, -AXLE_CROSS / 2, AXLE_CROSS / 2, AXLE_Z - AXLE_ARM / 2, AXLE_Z + AXLE_ARM / 2)
             + box(-0.1, STUB_BODY + 0.1, -AXLE_ARM / 2, AXLE_ARM / 2, AXLE_Z - AXLE_CROSS / 2, AXLE_Z + AXLE_CROSS / 2))
    part = body - cross
    part.label = "rig_stub"
    return part


def rig_stand() -> bd.Part:
    """Technic T stand, build axes: x = axle direction (slab 7.8 thick, x -3.9..3.9), y along the foot, z up
    (table z = 0). Foot: 7 units with vertical pin holes; post: horizontal pin holes every unit, the top one
    (z = 3.9 + 56) is where the 3L LEGO axle turns."""
    half_t = 3.9
    foot_half = STAND_UNITS * PITCH / 2 - 0.1            # 27.9
    z_axle = 3.9 + AXLE_K * PITCH                         # 59.9
    gus = 2 * PITCH
    prof = [(-foot_half, 0.0), (foot_half, 0.0), (foot_half, 7.8), (half_t + 4.0, 7.8), (half_t, 7.8 + gus),
            (half_t, z_axle), (-half_t, z_axle), (-half_t, 7.8 + gus), (-half_t - 4.0, 7.8), (-foot_half, 7.8)]
    body = prism_yz(prof, -half_t, half_t)
    body = body + bd.Pos(0, 0, z_axle) * bd.Rot(0, 90, 0) * bd.Cylinder(half_t, 2 * half_t)   # round top
    tools = []
    for k in range(-(STAND_UNITS // 2), STAND_UNITS // 2 + 1):     # vertical holes in the foot
        if k == 0:
            continue
        y = k * PITCH
        tools += [cyl(PIN_D / 2, -0.1, 7.9, 0, y), cyl(CB_D / 2, -0.1, CB_DEPTH, 0, y),
                  cyl(CB_D / 2, 7.8 - CB_DEPTH, 7.9, 0, y)]
    for k in range(0, AXLE_K + 1):                                 # horizontal (x) holes in the post
        z = 3.9 + k * PITCH
        hole = bd.Rot(0, 90, 0) * bd.Cylinder(PIN_D / 2, 2 * half_t + 0.2)
        cb = bd.Rot(0, 90, 0) * bd.Cylinder(CB_D / 2, CB_DEPTH * 2)
        tools += [bd.Pos(0, 0, z) * hole, bd.Pos(half_t, 0, z) * cb, bd.Pos(-half_t, 0, z) * cb]
    part = body - bd.Compound(tools)
    part.label = "rig_stand"
    return part


# ======================================================================
# stand-ins (not printed): for the checks and the assembly picture
def motor_standin(i: int) -> bd.Part:
    mx, my = motor_xy(i)
    m = cyl(MOTOR_D / 2, MOTOR_BOT_Z, MOTOR_TOP_Z, mx, my) + cyl(SHAFT_D / 2, MOTOR_TOP_Z, MOTOR_TOP_Z + SHAFT_L, mx, my)
    m.label = f"motor_8520_M{i + 1}"
    return m


def prop_standin(i: int) -> bd.Part:
    mx, my = motor_xy(i)
    p = cyl(PROP_D / 2, MOTOR_TOP_Z + PROP_Z0, MOTOR_TOP_Z + PROP_Z1, mx, my)
    p.label = f"prop_disc_M{i + 1}"
    return p


def battery_standin(h: float = BATT[2]) -> bd.Part:
    b = box(-BATT[0] / 2, BATT[0] / 2, -BATT[1] / 2, BATT[1] / 2, -h, 0)
    b.label = "battery_max"
    return b


def electronics_envelope() -> bd.Part:
    """Worst case: anything on the deck up to ELEC_TOP within the deck outline (a 30-pin board would overhang x)."""
    e = box(-DECK_X / 2, DECK_X / 2, -DECK_Y / 2, DECK_Y / 2, DECK_T + 0.5, ELEC_TOP)
    e.label = "electronics_envelope"
    return e


def guard_at(i: int) -> bd.Part:
    mx, my = motor_xy(i)
    return bd.Pos(mx, my, ARM_H) * bd.Rot(0, 0, MOTOR_ANGLES[i]) * prop_guard()


def leg_at(i: int) -> bd.Part:
    a = MOTOR_ANGLES[i]
    return bd.Rot(0, 0, a) * bd.Pos(LEG_S, 0, 0) * landing_leg()


def cradle_at() -> bd.Part:
    return bd.Pos(0, 0, DECK_T + FOAM_T) * imu_cradle()


def assembly_parts(guards: bool = True, legs: bool = True) -> list[bd.Part]:
    parts = [frame(), cradle_at()]
    if guards:
        parts += [guard_at(i) for i in range(4)]
    if legs:
        parts += [leg_at(i) for i in range(4)]
    return parts


COLORS = {"drone_frame": "#3a6ea5", "prop_guard": "#f0a030", "landing_leg": "#444444", "imu_cradle": "#2f9e6e",
          "motor": "#b0b0b0", "prop": "#e0e0e0", "battery": "#c04040", "board": "#205020", "rig": "#7a5ac8"}


def _colored(p: bd.Part, key: str, label: str) -> bd.Part:
    p.color = bd.Color(COLORS[key])
    p.label = label
    return p


# ======================================================================
@step(out="../STEP/drone_frame.step")
def drone_frame():
    return frame()


@step(out="../STEP/prop_guard.step")
def drone_prop_guard():
    return prop_guard()


@step(out="../STEP/landing_leg.step")
def drone_landing_leg():
    return bd.Pos(0, 0, LEG_LEN / 2) * bd.Rot(0, -90, 0) * landing_leg()    # print pose: on its side (x down)


@step(out="../STEP/imu_cradle.step")
def drone_imu_cradle():
    return imu_cradle()


@step(out="../STEP/rig_stub.step")
def drone_rig_stub():
    return bd.Pos(0, 0, STUB_BODY) * bd.Rot(0, 90, 0) * rig_stub()      # print pose: outer face down


@step(out="../STEP/rig_stand.step")
def drone_rig_stand():
    return bd.Pos(0, 0, 3.9) * bd.Rot(0, 90, 0) * rig_stand()           # print pose: on its side


@step(out="../STEP/drone_assembly.step")
def drone_assembly():
    kids = [_colored(frame(), "drone_frame", "drone_frame"),
            _colored(cradle_at(), "imu_cradle", "imu_cradle")]
    kids += [_colored(guard_at(i), "prop_guard", f"prop_guard_M{i + 1}") for i in range(4)]
    kids += [_colored(leg_at(i), "landing_leg", f"landing_leg_{i + 1}") for i in range(4)]
    kids += [_colored(motor_standin(i), "motor", f"motor_M{i + 1}") for i in range(4)]
    kids += [_colored(prop_standin(i), "prop", f"prop_M{i + 1}") for i in range(4)]
    kids.append(_colored(battery_standin(BATT_NOMINAL_H), "battery", "battery_1S"))
    board = box(-19.5, 19.5, -15.5, 15.5, DECK_T + STANDOFF, DECK_T + STANDOFF + 1.6)
    kids.append(_colored(board, "board", "esp32_board_39x31"))
    imu = box(-GY521[0] / 2, GY521[0] / 2, -GY521[1] / 2, GY521[1] / 2, 0, GY521[2])
    kids.append(_colored(bd.Pos(0, 0, DECK_T + FOAM_T + CR_FLOOR) * imu, "board", "gy521"))
    return bd.Compound(children=kids, label="drone_assembly")


def rig_layout(axis: str = "roll", angle: float = 0.0):
    """Test rig placement: drone rolled by angle about the axle; stands' inner faces 1 mm off the stub."""
    edge = DECK_X / 2 if axis == "roll" else DECK_Y / 2
    stand_c = edge + STUB_BODY + 1.0 + 3.9
    z_axle_table = 3.9 + AXLE_K * PITCH
    lift = z_axle_table - AXLE_Z                     # drone deck underside height over the table at angle 0
    rot = bd.Rot(angle, 0, 0) if axis == "roll" else bd.Rot(0, angle, 0)
    drone = []
    for p in assembly_parts(guards=True, legs=False):
        drone.append(p)
    drone += [prop_standin(i) for i in range(4)] + [motor_standin(i) for i in range(4)]
    drone.append(battery_standin(BATT_NOMINAL_H))
    stubs = [bd.Pos(edge, 0, 0) * rig_stub(), bd.Pos(-edge, 0, 0) * bd.Rot(0, 0, 180) * rig_stub()]
    if axis == "pitch":
        stubs = [bd.Rot(0, 0, 90) * s for s in stubs]
    moved = [bd.Pos(0, 0, lift) * bd.Pos(0, 0, AXLE_Z) * rot * bd.Pos(0, 0, -AXLE_Z) * p for p in drone + stubs]
    stands = [bd.Pos(stand_c, 0, 0) * rig_stand(), bd.Pos(-stand_c, 0, 0) * rig_stand()]
    if axis == "pitch":
        stands = [bd.Rot(0, 0, 90) * s for s in stands]
    return moved, stands, stand_c


@step(out="../STEP/test_rig_assembly.step")
def drone_test_rig_assembly():
    moved, stands, _ = rig_layout("roll", 20.0)
    kids = []
    for p in moved:
        lab = p.label or ""
        key = ("drone_frame" if "frame" in lab else "prop_guard" if "guard" in lab else "imu_cradle" if "cradle" in lab
               else "prop" if "prop" in lab else "motor" if "motor" in lab else "battery" if "battery" in lab else "rig")
        kids.append(_colored(p, key, lab or "part"))
    kids += [_colored(s, "rig", f"rig_stand_{k + 1}") for k, s in enumerate(stands)]
    return bd.Compound(children=kids, label="test_rig_roll_20deg")


if __name__ == "__main__":
    drone_frame()
    drone_prop_guard()
    drone_landing_leg()
    drone_imu_cradle()
    drone_rig_stub()
    drone_rig_stand()
    drone_assembly()
    drone_test_rig_assembly()
