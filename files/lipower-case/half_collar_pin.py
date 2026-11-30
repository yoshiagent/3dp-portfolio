"""2L Technic friction pin with a half-thickness collar, for the lipower_case base floor holes (user's request
2026-11-30). The floor holes have no counterbore, so a normal collar (1.6 = two 0.8 counterbores) would hold the
base 0.8 off the beam under it. This pin keeps only the half of the collar that sits in the beam's counterbore:
the collar is 0.8 thick and lies just below the mating plane (z = 0), so the base sits flush on the beam.

Assembly orientation (axis z, mating plane z = 0):
  lower half  z -7.9 .. 0   into a LEGO beam: collar z -0.8 .. 0 in its counterbore, tip lip snaps into the far one
  upper half  z  0 .. 7.9   through the 3.8 mm base floor: a lip snaps over the floor's top face (z 3.8), the rest
                            stands 4.1 into the base, where the floor holes leave 4.3 of room; a second lip at the
                            tip still works in an ordinary beam
Each half is split by a slot so it springs; two flats (4.0 apart) let it print lying down, the slots vertical.
Print file: 3MF/half_collar_pin_x8.3mf (8 pins). Run from lipower_case/ with cadgen python.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

from cadgen import build123d as bd
from cadgen import step

HERE = Path(__file__).resolve().parent

HALF_L = 7.9                  # each half from the mating plane (2L pin, 15.8 overall)
SHAFT_D = 4.8                 # LEGO hole 4.8
COLLAR_D, COLLAR_T = 5.9, 0.8  # in a 6.2 x 0.8 counterbore: 0.15 a side, half the usual 1.6 thickness
LIP_D, LIP_L = 5.1, 0.7       # snap lips
TIP_D = 4.4                   # tip lead-in
FLOOR_T = 3.8                 # lipower_case base floor (BASE_H - PCB_T - BACK_ROOM - 0.4 - ... = 3.8)
FLAT = 4.0                    # across the print flats
SLOT_W = 1.0
SOLID = 0.8                   # unslotted length each side of the collar


def cyl(d, z0, z1) -> bd.Part:
    return bd.Pos(0, 0, (z0 + z1) / 2) * bd.Cylinder(d / 2, z1 - z0)


def cone(d0, d1, z0, z1) -> bd.Part:
    return bd.Pos(0, 0, z0) * bd.Cone(d0 / 2, d1 / 2, z1 - z0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN))


def lip(z0, up: bool) -> bd.Part:
    """A snap lip from z0 (its flat face) LIP_L long, tapering towards the tip side."""
    if up:
        return cyl(LIP_D, z0, z0 + 0.3) + cone(LIP_D, SHAFT_D, z0 + 0.3, z0 + LIP_L)
    return cyl(LIP_D, z0 - 0.3, z0) + cone(SHAFT_D, LIP_D, z0 - LIP_L, z0 - 0.3)


def pin() -> bd.Part:
    body = cyl(SHAFT_D, -HALF_L + 0.5, HALF_L - 0.5)
    body += cone(SHAFT_D, TIP_D, HALF_L - 0.5, HALF_L) + cone(TIP_D, SHAFT_D, -HALF_L, -HALF_L + 0.5)
    body += cyl(COLLAR_D, -COLLAR_T, 0.0)
    # upper: lip over the floor top (its flat face just above z 3.8), and one under the tip for ordinary beams
    body += lip(FLOOR_T + 0.05, up=True) + lip(7.0 + 0.05, up=True)
    # lower: tip lip in the far counterbore of the beam (beam top at 0: far counterbore z -7.0 .. -7.8)
    body += lip(-7.0 - 0.05, up=False)
    cut = [bd.Pos(0, 0, (HALF_L + SOLID) / 2 + 0.5) * bd.Box(SLOT_W, 10, HALF_L - SOLID + 1.0),
           bd.Pos(0, 0, -(HALF_L + COLLAR_T + SOLID) / 2 - 0.5) * bd.Box(SLOT_W, 10, HALF_L - COLLAR_T - SOLID + 1.0)]
    flats = bd.Box(10, FLAT, 2 * HALF_L + 2)
    part = (body - bd.Compound(cut)) & flats
    part.label = "half_collar_pin"
    return part


def print_pose(p: bd.Part) -> bd.Part:
    """Axis along x, the flats on the bed (pin y -> z), slots vertical."""
    q = bd.Rot(0, 0, 90) * (bd.Rot(90, 0, 0) * p)
    bb = q.bounding_box()
    return bd.Pos(-bb.min.X, -bb.min.Y, -bb.min.Z) * q


@step(out="../STEP/half_collar_pin.step")
def half_collar_pin():
    return pin()


if __name__ == "__main__":
    half_collar_pin()
    sys.path.insert(0, str(HERE))
    import print_plate as pp
    pp.sp.PLATE_W = 120.0
    v, t = pp.mesh(print_pose(pin()))
    placed = pp.sp.layout([(f"half_collar_pin_{i + 1}", v, t) for i in range(8)])
    pp.sp.write_3mf(placed, pp.OUT / "half_collar_pin_x8.3mf")
    allv = np.vstack([v for _, v, _ in placed])
    print(f"wrote half_collar_pin_x8.3mf: footprint {np.ptp(allv[:, 0]):.1f} x {np.ptp(allv[:, 1]):.1f}, "
          f"height {allv[:, 2].max():.2f}, triangles {len(t)} each")
