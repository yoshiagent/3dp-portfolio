"""Car post for the power-bank tray (powerbank_tray.py), print four (all the same).

In the car (../car_model) the power-bank tray takes the two-cell battery tray's place: turned over under the
breadboard tray, open face down. The banks stick 6.7 out of that face over the whole pocket (|x| < 49.05,
|y| < 26.05 about the tray centre), right where the old posts (car_parts.deck_post, x = +-48 along y) stood, so the
new posts are turned 90 deg and stand under the long walls:
  footprint   15.4 x 7.4 (x 36.3 .. 51.7 each side, y = tray centre +-32 +-3.7), two Technic units along x
  pin holes   x = +-40, +-48 (tray holes (+-40, +-32), (+-48, +-32)), through, counterbored both ends; the same
              columns hold the 2L pins down into the chassis (holes at y = -16 and -80 there)
  height      from the chassis plate top (z 21.1) to 0.6 under the tray: the stack goes up RAISE = 4.0 over the
              old one (user's request 2026-12-10: the old battery holder touched the motor frame), so the banks
              clear the TT motor frame (top 60.5) by 3.2 and the posts are 48.7 high.
Local frame: x along the two holes (centred), y across, z from 0 (chassis) up. Print lying on a 15.4 x 48.7 side,
so the layers run along the post (as the old posts).

Run with cadgen python from this folder:  python powerbank_post.py
"""
from __future__ import annotations

from cadgen import build123d as bd
from cadgen import step

PIN_D, CB_D, CB_DEPTH = 4.94, 6.2, 0.8
PITCH = 8.0

CHASSIS_TOP = 21.1          # car_parts.Z1
OLD_TRAY_FACE = 66.4        # car_parts.TRAY_FACE
RAISE = 4.0
TRAY_FACE = OLD_TRAY_FACE + RAISE   # 70.4
POST_TOP = TRAY_FACE - 0.6          # 69.8
POST_H = POST_TOP - CHASSIS_TOP     # 48.7
POST_L, POST_W = 2 * PITCH - 0.6, PITCH - 0.6   # 15.4 x 7.4
HOLE_X = (-PITCH / 2, PITCH / 2)
POST_CX = 44.0              # |x| of the post centre in the car (holes at 40 and 48)
POST_DY = 32.0              # post y = tray centre +- 32


def _hole(x: float) -> bd.Part:
    a = (bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    cut = bd.Pos(x, 0, -1) * bd.Cylinder(PIN_D / 2, POST_H + 2, align=a)
    cut += bd.Pos(x, 0, -1) * bd.Cylinder(CB_D / 2, CB_DEPTH + 1, align=a)
    cut += bd.Pos(x, 0, POST_H - CB_DEPTH) * bd.Cylinder(CB_D / 2, CB_DEPTH + 1, align=a)
    return cut


def post_body() -> bd.Part:
    body = bd.Box(POST_L, POST_W, POST_H, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    body -= bd.Compound([_hole(x) for x in HOLE_X])
    body.label = "powerbank_post"
    body.color = "#9ca3af"
    return body


@step(out="powerbank_post.step")
def powerbank_post():
    return post_body()


def placed(shape: bd.Part, s: int, tray_yc: float, side: int) -> bd.Part:
    """Post in vehicle coordinates: s = 1 right / -1 left, side = +1 front / -1 rear of the tray centre."""
    return bd.Pos(s * POST_CX, tray_yc + side * POST_DY, CHASSIS_TOP) * shape


if __name__ == "__main__":
    powerbank_post()
