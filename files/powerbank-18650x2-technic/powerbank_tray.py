"""LEGO Technic tray for two single-18650 "lipstick" power banks side by side, FDM printed in PLA.

Rev 2 (2026-12-10, user's request): the same 13 x 9 x 3 footprint as the two-cell 18650 battery tray
(3dp-portfolio works/battery-18650x2-technic), so it takes that tray's place in the car (../car_model): turned
over under the breadboard tray, back to back, on four posts. Pocket 0.5 shorter and 0.5 narrower than rev 1,
no Technic holes in the end wall opposite the USB slots, and only the pin holes the car uses:
  back face   (to the breadboard tray)  (+-40, +-32), (0, +-32) through the long walls and (+-40, 0) in the floor
  open face   (to the posts)            (+-40, +-32), (+-48, +-32) through the long walls
  long sides  (to add Technic parts)    x = +-8 .. +-32 (the columns without a vertical hole, so no holes cross),
                                        z = 0, +-8: 48 blind holes 7.9 deep, the pocket wall left whole
The posts are new (powerbank_post.py): turned 90 deg under the long walls, since the banks stick 6.7 out of the
open face where the old posts stood.

Power bank (one): 98 long x 26 wide x 22.5 high (user's measurement, 2026-12-09). Ports on one end face, both
centred across its width: Micro-USB IN and USB-A OUT stacked.

Frame: 13 x 9 x 3 Technic units (103.4 x 71.4 x 23.6). Origin at the centre, x along the banks, z up, open face
at +z, the port end at +x. Pocket 98.1 x 52.0 (0.05 at each end, none across since 2026-12-11: a snug fit, the tray hangs upside down in
the car), floor 7.8 (one pin half). End walls 2.65; long walls 9.65.
Port end: one slot per bank, 18 wide, through the end wall from the pocket floor to the open face, centred on the
bank, so the plugs reach the ports either way up and a cable drops in. The end-wall posts left between and
beside the slots stop the banks sliding out.
Pin holes Dia 4.94, counterbore 6.2 x 0.8 at each face they open on.

Run with cadgen python from this folder:  python powerbank_tray.py   (STEP; print mesh: print_plate.py)
"""
from __future__ import annotations

from cadgen import build123d as bd
from cadgen import step

PITCH = 8.0
NX, NY = 13, 9
FRAME_L = NX * PITCH - 0.6          # 103.4
FRAME_W = NY * PITCH - 0.6          # 71.4
FRAME_H = 23.6                      # 3 units
CORNER_R = 3.7
PIN_D, CB_D, CB_DEPTH = 4.94, 6.2, 0.8

BANK_L, BANK_W, BANK_H = 98.0, 26.0, 22.5
POCKET_L = 98.1
POCKET_W = 52.0                     # 2026-12-11 (user): 0.1 narrower, the two 26 banks with no gap across
FLOOR_T = 7.8
Z0, ZT = -FRAME_H / 2, FRAME_H / 2
POCKET_Z = Z0 + FLOOR_T             # -4.0
BANK_Y = BANK_W / 2                 # bank centres at y = +-13
USB_SLOT_W = 18.0

WALL_Y = 32.0
THROUGH_X = (-48.0, -40.0, 0.0, 40.0, 48.0)   # vertical through holes in both long walls (y = +-32)
FLOOR_HOLES = ((-40.0, 0.0), (40.0, 0.0))     # floor, from the back face
# side holes in both long walls, for adding Technic parts (2026-12-10): every grid column that has no vertical
# hole (so no two holes cross), three rows; blind, one pin half deep, so the pocket wall stays whole
SIDE_X = tuple(x for x in (-32.0, -24.0, -16.0, -8.0, 8.0, 16.0, 24.0, 32.0) if x not in THROUGH_X)
SIDE_Z = (-8.0, 0.0, 8.0)
SIDE_DEPTH = 7.9                              # from the outer face (y = +-35.7) to y = +-27.8; pocket at +-26.0
POST_HOLES = [(x, s * WALL_Y) for x in (-48.0, -40.0, 40.0, 48.0) for s in (1, -1)]
BACK_HOLES = [(x, s * WALL_Y) for x in (-40.0, 0.0, 40.0) for s in (1, -1)] + list(FLOOR_HOLES)


def _cyl(r, z0, z1, x, y):
    return bd.Pos(x, y, z0) * bd.Cylinder(r, z1 - z0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))


def _vertical_hole(x, y, z_bot, z_top, cb_bottom=True, cb_top=True):
    cut = _cyl(PIN_D / 2, z_bot - 1, z_top + 1, x, y)
    if cb_bottom:
        cut += _cyl(CB_D / 2, z_bot - 1, z_bot + CB_DEPTH, x, y)
    if cb_top:
        cut += _cyl(CB_D / 2, z_top - CB_DEPTH, z_top + 1, x, y)
    return cut


def _side_hole(x, s, z):
    """Blind pin hole into the long wall at y = s * FRAME_W / 2, counterbored at the face."""
    a = (bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    loc = bd.Pos(x, s * (FRAME_W / 2 + 1), z) * bd.Rot(90 * s, 0, 0)   # local +z points to -s*y (into the wall)
    return loc * (bd.Cylinder(PIN_D / 2, SIDE_DEPTH + 1, align=a) + bd.Cylinder(CB_D / 2, CB_DEPTH + 1, align=a))


def tray_body() -> bd.Part:
    body = bd.Box(FRAME_L, FRAME_W, FRAME_H)
    body = bd.fillet(body.edges().filter_by(bd.Axis.Z), CORNER_R)
    # pocket for the two banks, open at the top
    body -= bd.Pos(0, 0, POCKET_Z) * bd.Box(POCKET_L, POCKET_W, FRAME_H,
                                             align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    # USB slots through the +x end wall, one per bank, pocket floor to top
    wall_x0 = POCKET_L / 2 - 0.5
    for s in (1, -1):
        body -= bd.Pos(wall_x0, s * BANK_Y, POCKET_Z) * bd.Box(
            FRAME_L, USB_SLOT_W, FRAME_H, align=(bd.Align.MIN, bd.Align.CENTER, bd.Align.MIN))
    cuts = [_vertical_hole(x, s * WALL_Y, Z0, ZT) for x in THROUGH_X for s in (1, -1)]
    cuts += [_vertical_hole(x, y, Z0, POCKET_Z, cb_top=False) for x, y in FLOOR_HOLES]
    cuts += [_side_hole(x, s, z) for x in SIDE_X for z in SIDE_Z for s in (1, -1)]
    body -= bd.Compound(cuts)
    body.label = "powerbank_tray"
    body.color = "#3b82f6"
    return body


def bank(y: float) -> bd.Part:
    """Stand-in for one power bank, ports marked on its +x end face."""
    b = bd.Pos(0, y, POCKET_Z) * bd.Box(BANK_L, BANK_W, BANK_H, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    b = bd.fillet(b.edges().filter_by(bd.Axis.X), 1.5)
    face_x = BANK_L / 2
    usb_a = bd.Pos(face_x - 6, y, POCKET_Z + 7) * bd.Box(12.5, 12.2, 5.0, align=(bd.Align.MIN, bd.Align.CENTER, bd.Align.CENTER))
    micro = bd.Pos(face_x - 5, y, POCKET_Z + 15.5) * bd.Box(6, 7.6, 2.6, align=(bd.Align.MIN, bd.Align.CENTER, bd.Align.CENTER))
    b = b - usb_a - micro
    b.label = "bank"
    b.color = "#facc15"
    return b


@step(out="powerbank18650x2_technic.step")
def powerbank_tray():
    body = tray_body()
    bb = body.bounding_box()
    assert abs(bb.size.X - FRAME_L) < 0.01 and abs(bb.size.Y - FRAME_W) < 0.01 and abs(bb.size.Z - FRAME_H) < 0.01
    return body


if __name__ == "__main__":
    powerbank_tray()
