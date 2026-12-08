"""MG90S seat for the owl head, pinned sideways to a breadboard tray, user's request 2026-12-08:
"MG90S seat, its side fixed with Technic to the front side of the car's breadboard tray, as simple as possible".

User's choices (2026-12-08): servo tabs one unit (8 mm) above the tray top; the servo held by its own two
tab screws.

One printed block, 39.4 x 23.2 x 23.8 (5 x - x 3 Technic units):
  back face   against the tray's side face (0.6 gap, the Technic spacing), 4 counterbored blind pin holes
              (x = -16, 8; the tray's two side-hole rows), joined with 4 LEGO 2L friction pins. Both trays of
              ../../tt_motor_adapter (breadboard_technic 13 x 9, breadboard_wide_technic 13 x 15) are 15.8 high
              with side holes at +-4 on every face, so the seat fits any face of either, on any 8 mm column.
  U slot      the servo body drops in from the top; the slot is open at the front and at the bottom (the
              servo hangs 18.5 under its tabs, 5.3 above the seat bottom), so the cable goes in from the front.
  tabs        rest on the seat top, 2 pilot holes D1.6 x 10 for the servo's own M2 self-tapping screws.
  cable       a groove in the shaft-end wall, open to the front and the bottom: the cable leaves the servo
              low at that end.
The shaft sits on a grid column (x = 0), so the owl is centred on the column the seat is pinned around.
Print: back face down (pin holes vertical), no supports.

Servo frame of ../../mg90s_technic (as ultrasonic_owl): shaft on z through (0, 0), z = 0 under the tabs,
body along x (shaft end at x = +6), owl front toward -y; the tray is behind, at +y.
Servo sizes from mg90s_side_assembly (datasheet + the user's photo); tab screw span 28 as in
../../tt_motor_adapter/build_mg90s_technic.py (measure and correct).
"""
from __future__ import annotations

import sys
from pathlib import Path

from cadgen import build123d as bd
from cadgen import read_step, step

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
import ultrasonic_owl as O  # noqa: E402
from ultrasonic_case import box, servo_parts, ycyl, zcyl  # noqa: E402

S = servo_parts
TRAY_STEP = ROOT / "tt_motor_adapter" / "out" / "breadboard_technic.step"

PITCH = 8.0
PIN_D, CB_D, CB_DEPTH, PIN_DEPTH = 4.94, 6.2, 0.8, 8.4     # as the trays
TECH_GAP = 0.6                                           # seat back face to the tray face
TRAY_H = 15.8
LIFT = PITCH                                             # tab underside above the tray top (user)

Z_TOP = 0.0                                              # seat top = tab underside
Z_BOT = -(TRAY_H + LIFT)                                 # -23.8: level with the tray bottom (3 units)
TRAY_ZC = Z_BOT + TRAY_H / 2                             # -15.9
PIN_ROWS = (TRAY_ZC - PITCH / 2, TRAY_ZC + PITCH / 2)    # -19.9, -11.9: the tray's side-hole rows
PIN_COLS = (-2 * PITCH, PITCH)                           # -16, 8: on the tray's grid, around the body

X0, X1 = -4.0 - 19.7, -4.0 + 19.7                        # 5 units wide, centred between the two pin columns
BODY_CLEAR = 0.4
SLOT_X = (S.SHAFT_END - S.BODY_L - BODY_CLEAR, S.SHAFT_END + BODY_CLEAR)   # -17.2 .. 6.4
SLOT_Y = S.BODY_W / 2 + BODY_CLEAR                       # 6.5
WALL = PIN_DEPTH + CB_DEPTH                              # 9.2: blind pin holes leave 0.8 to the slot
Y_BACK = SLOT_Y + WALL                                   # 15.7
Y_FRONT = -SLOT_Y - 1.0                                  # -7.5: arms 1 past the slot (tab width 11)
Y_TRAY = Y_BACK + TECH_GAP                               # 16.3: tray face
CORNER_R = 2.0

SCREW_SPAN = 28.0                                        # tab screw holes (measure)
PILOT_D, PILOT_DEPTH = 1.6, 10.0
SCREW_X = tuple(S.BODY_CX + s * SCREW_SPAN / 2 for s in (-1, 1))          # -19.4, 8.6
CABLE_T, CABLE_H = 2.5, 6.0                              # groove depth into the end wall, height above the body
BODY_BOT = -S.TAB_Z                                      # -18.5


def seat() -> bd.Part:
    body = bd.fillet(box(X0, X1, Y_FRONT, Y_BACK, Z_BOT, Z_TOP).edges().filter_by(bd.Axis.Z), CORNER_R)
    body -= box(SLOT_X[0], SLOT_X[1], Y_FRONT - 1, SLOT_Y, Z_BOT - 1, Z_TOP + 1)
    body -= box(SLOT_X[1] - 0.5, SLOT_X[1] + CABLE_T, Y_FRONT - 1, SLOT_Y, Z_BOT - 1, BODY_BOT + CABLE_H)
    for x in SCREW_X:
        body -= zcyl(PILOT_D, Z_TOP - PILOT_DEPTH, Z_TOP + 1, x, 0.0)
    for x in PIN_COLS:
        for z in PIN_ROWS:
            body -= ycyl(PIN_D, Y_BACK - PIN_DEPTH, Y_BACK + 1, x, z)
            body -= ycyl(CB_D, Y_BACK - CB_DEPTH, Y_BACK + 1, x, z)
    body.label, body.color = "owl_servo_seat", bd.Color("#e07a2e")
    return body


def pins() -> list:
    """4 LEGO 2L friction pins (not printed): half in the seat, half in the tray."""
    out = []
    for x in PIN_COLS:
        for z in PIN_ROWS:
            p = ycyl(4.8, Y_TRAY - 7.8, Y_TRAY + 7.8, x, z)
            p.label, p.color = "LEGO 2L pin (not printed)", bd.Color("#202020")
            out.append(p)
    return out


def tab_screws() -> list:
    out = []
    for x in SCREW_X:
        s = zcyl(3.6, S.TAB_T, S.TAB_T + 1.2, x, 0.0) + zcyl(2.0, S.TAB_T - 8.0, S.TAB_T + 0.01, x, 0.0)
        s.label, s.color = "M2 tab screw (servo's own)", bd.Color("#707070")
        out.append(s)
    return out


def tray() -> bd.Part:
    """breadboard_technic (13 x 9 x 2), a long face toward the seat, a column on x = 0."""
    t = bd.Pos(0, Y_TRAY + 35.7, TRAY_ZC) * read_step(str(TRAY_STEP))
    t.label, t.color = "breadboard tray (tt_motor_adapter)", bd.Color("#d8dde3")
    return t


def assembly(angle: float = 0.0) -> bd.Compound:
    owl = O.assembly(angle)
    return bd.Compound(children=[seat(), *pins(), *tab_screws(), tray(), *owl.children], label="owl_on_seat")


@step(out="../STEP/owl_servo_seat.step")
def owl_servo_seat():
    s = bd.Rot(-90, 0, 0) * seat()                       # print pose: back face (+y) down
    return bd.Pos(0, 0, -s.bounding_box().min.Z) * s


@step(out="../STEP/owl_servo_seat_assembly.step")
def owl_servo_seat_assembly():
    return assembly()


@step(out="../STEP/owl_servo_seat_turned.step")
def owl_servo_seat_turned():
    return assembly(60.0)


if __name__ == "__main__":
    owl_servo_seat()
