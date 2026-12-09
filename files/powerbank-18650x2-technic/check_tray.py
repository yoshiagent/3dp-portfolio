"""Probe the tray: pocket and slot edges, floor, clearance to the banks, holes open along their axes."""

import build123d as bd
from cad.build123d import closest_points

from powerbank_tray import powerbank_tray, bank, BANK_Y, POCKET_Z

tray = powerbank_tray().shape


def solid_at(x, y, z):
    return tray.is_inside(bd.Vector(x, y, z))


checks = {
    "pocket +x edge 49.3": (not solid_at(49.2, -20, 0)) and solid_at(49.4, 24, 0),
    "pocket +y edge 26.3": (not solid_at(4, 26.2, 4)) and solid_at(4, 26.4, 4),
    "floor top at z=-4.0": solid_at(4, 4, -4.1) and not solid_at(4, 4, -3.9),
    "USB slot bank A open (y=13, through wall)": all(not solid_at(x, 13, -3.5) for x in (50, 54, 58, 59.6)),
    "USB slot bank A edges y=4 / y=22": solid_at(55, 3.9, 0) and not solid_at(55, 4.1, 0)
                                         and not solid_at(55, 21.9, 0) and solid_at(55, 22.1, 0),
    "middle post stops banks (x=50, y=0)": solid_at(50, 0, 0),
    "side post stops bank (x=50, y=24)": solid_at(50, 24, 0),
    "ring hole open (-56, 0) full height": all(not solid_at(-56, 0, z) for z in (-11, -5, 0, 5, 11)),
    "floor hole open (40, 16)": all(not solid_at(40, 16, z) for z in (-11, -8, -4.5)),
    "side hole long wall (0, y, 8) into pocket": all(not solid_at(0, y, 8) for y in (35, 30, 27)),
    "side hole lowest row blind in floor": (not solid_at(8, 33, -8)) and solid_at(8, 20, -8),
}
for name, ok in checks.items():
    print(("PASS " if ok else "FAIL ") + name)

for y in (BANK_Y, -BANK_Y):
    d = closest_points(tray, bank(y)).distance
    print(f"bank at y={y:+.1f}: gap to tray {d:.3f} mm (0 = resting on the floor)")
assert all(checks.values())

