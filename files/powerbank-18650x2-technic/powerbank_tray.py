"""LEGO Technic tray for two single-18650 "lipstick" power banks side by side, FDM printed in PLA.

Modelled on the 2 x 18650 battery-holder tray (3dp-portfolio works/battery-18650x2-technic): same 8 mm grid,
same 9-unit width and 3-unit height, so it pins back-to-back to the breadboard tray along its width.

Power bank (one): 98 long x 26 wide x 22.5 high (user's measurement, 2026-12-09). Ports on one end face, both
centred across its width: Micro-USB IN and USB-A OUT stacked one above the other.

Frame: 15 x 9 x 3 Technic units (119.4 x 71.4 x 23.6). Origin at the centre, x along the banks, z up, the port
end at +x. Pocket 98.6 x 52.6 (0.3 clearance round the pair), open at the top, floor 7.8 (one pin half, as in
the reference): a bank stands 6.7 above the frame top, easy to grip.
Port end: one slot per bank, 18 wide, through the end wall from the pocket floor to the top, centred on the
bank, so a USB-A plug's overmould (about 16 x 9) and a Micro-USB plug both reach the ports whichever way up the
bank lies, and a cable drops in from above. The posts left between the slots (8 wide in the middle, 13.7 at the
sides) still stop the banks sliding out. No pin holes in that wall: they would break into the slots.
Pin holes (pin 4.94, counterbore 6.2 x 0.8), all on the 8 mm grid:
  - a ring of vertical through holes in both long walls (15 each) and the closed end wall (7)
  - floor: 11 x 5 through holes under the pocket (x = 0 .. +-40, y = 0, +-8, +-16), counterbored below
  - sides: three rows (z = 0, +-8) in both long walls (15 each) and the closed end wall (7); the upper two rows
    open into the pocket, the lowest is blind in the floor

Check: cad model dfm "$ID" --process printing --technology fdm --material pla
"""
import build123d as bd
from cad import model

PITCH = 8.0
NX, NY = 15, 9
FRAME_L = NX * PITCH - 0.6          # 119.4
FRAME_W = NY * PITCH - 0.6          # 71.4
FRAME_H = 23.6                      # 3 units
CORNER_R = 3.7
PIN_D, CB_D, CB_DEPTH = 4.94, 6.2, 0.8

BANK_L, BANK_W, BANK_H = 98.0, 26.0, 22.5
CLEAR = 0.3
POCKET_L = BANK_L + 2 * CLEAR       # 98.6
POCKET_W = 2 * BANK_W + 2 * CLEAR   # 52.6
FLOOR_T = 7.8
Z0, ZT = -FRAME_H / 2, FRAME_H / 2
POCKET_Z = Z0 + FLOOR_T             # -4.0
BANK_Y = BANK_W / 2                 # bank centres at y = +-13
USB_SLOT_W = 18.0

gx = [(i - (NX - 1) / 2) * PITCH for i in range(NX)]   # -56 .. 56
gy = [(j - (NY - 1) / 2) * PITCH for j in range(NY)]   # -32 .. 32


def _vertical_hole(x, y, z_bot, z_top, cb_bottom=True, cb_top=True):
    h = z_top - z_bot + 2
    cut = bd.Pos(x, y, z_bot - 1) * bd.Cylinder(PIN_D / 2, h, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    cb_h = CB_DEPTH + 1
    if cb_bottom:
        cut += bd.Pos(x, y, z_bot - 1) * bd.Cylinder(CB_D / 2, cb_h, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    if cb_top:
        cut += bd.Pos(x, y, z_top - CB_DEPTH) * bd.Cylinder(CB_D / 2, cb_h, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    return cut


def _side_hole(x, y, z, direction, depth):
    """Horizontal pin hole drilled from a face at (x, y, z) inward; direction is the inward unit axis."""
    rot = {(0, -1): bd.Rot(90, 0, 0), (0, 1): bd.Rot(-90, 0, 0), (1, 0): bd.Rot(0, 90, 0), (-1, 0): bd.Rot(0, -90, 0)}[direction]
    start = bd.Pos(x - direction[0] * 0.5, y - direction[1] * 0.5, z)
    a = (bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)
    return start * rot * (bd.Cylinder(PIN_D / 2, depth + 0.5, align=a) + bd.Cylinder(CB_D / 2, CB_DEPTH + 0.5, align=a))


def tray_body():
    body = bd.Box(FRAME_L, FRAME_W, FRAME_H)
    body = bd.fillet(body.edges().filter_by(bd.Axis.Z), CORNER_R)

    # pocket for the two banks, open at the top
    body -= bd.Pos(0, 0, POCKET_Z) * bd.Box(POCKET_L, POCKET_W, FRAME_H, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))
    # USB slots through the +x end wall, one per bank, pocket floor to top
    wall_x0 = POCKET_L / 2 - 0.5
    for s in (1, -1):
        body -= bd.Pos(wall_x0, s * BANK_Y, POCKET_Z) * bd.Box(
            FRAME_L, USB_SLOT_W, FRAME_H, align=(bd.Align.MIN, bd.Align.CENTER, bd.Align.MIN))

    cuts = []
    # floor: through holes under the pocket, counterbored below only
    fx = [x for x in gx if abs(x) + PIN_D / 2 < POCKET_L / 2 - 0.3]
    fy = [y for y in gy if abs(y) + PIN_D / 2 < POCKET_W / 2 - 0.3]
    cuts += [_vertical_hole(x, y, Z0, POCKET_Z, cb_top=False) for x in fx for y in fy]
    # vertical ring: both long walls, and the closed (-x) end wall
    for s in (1, -1):
        cuts += [_vertical_hole(x, s * gy[-1], Z0, ZT) for x in gx]
    cuts += [_vertical_hole(gx[0], y, Z0, ZT) for y in gy[1:-1]]
    # side holes, three rows
    side_depth = (FRAME_W - POCKET_W) / 2 + 0.5
    end_depth = (FRAME_L - POCKET_L) / 2 + 0.5
    for z in (-PITCH, 0.0, PITCH):
        for s in (1, -1):
            cuts += [_side_hole(x, s * FRAME_W / 2, z, (0, -s), side_depth) for x in gx]
        cuts += [_side_hole(-FRAME_L / 2, y, z, (1, 0), end_depth) for y in gy[1:-1]]
    body -= bd.Compound(cuts)

    body.label = "powerbank_tray"
    body.color = "#3b82f6"
    return body, len(fx) * len(fy)


def bank(y):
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


@model
def powerbank_tray():
    body, n_floor = tray_body()
    bb = body.bounding_box()
    assert abs(bb.size.X - FRAME_L) < 0.01 and abs(bb.size.Y - FRAME_W) < 0.01 and abs(bb.size.Z - FRAME_H) < 0.01
    assert n_floor == 55, n_floor
    return body


@model
def powerbank_tray_with_banks():
    tray = powerbank_tray().shape
    banks = [bank(BANK_Y), bank(-BANK_Y)]
    banks[0].label, banks[1].label = "bank_A", "bank_B"
    return bd.Compound(children=[tray, *banks], label="powerbank_tray_with_banks")


if __name__ == "__main__":
    powerbank_tray()
    powerbank_tray_with_banks()
