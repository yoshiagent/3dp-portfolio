"""Checks for the half-collar pin in the base floor holes. Run from lipower_case/ with cadgen python."""
import sys
sys.path.insert(0, "src")
from cadgen import build123d as bd
import lipower_case as L
import half_collar_pin as P

p = P.pin()
bb = p.bounding_box()
print("pin valid", p.is_valid, "solids", len(p.solids()), "volume", round(p.volume, 1), "z", round(bb.min.Z, 2), round(bb.max.Z, 2),
      "across flats", round(bb.size.Y, 2), "collar", round(bb.size.X, 2))
ok = p.is_valid and len(p.solids()) == 1
base, mod = L.base(), L.board_standin()
zb = -L.BASE_H
for x in L.SIDE_COLS:
    for y in L.FLOOR_ROWS:
        q = bd.Pos(x, y, zb) * p
        r = q & base
        v = 0 if r is None else r.volume
        if v > 1e-4:   # only the floor-top lip may bite (it snaps past the hole), nothing else
            rb = r.bounding_box()
            if rb.min.Z - zb < P.FLOOR_T - 0.8 or rb.max.Z - zb > P.FLOOR_T + 0.01:
                ok = False; print("  pin hits the base outside the lip zone", x, y, round(v, 3), round(rb.min.Z - zb, 2), round(rb.max.Z - zb, 2))
        for c in mod.children:
            r = q & c
            if r is not None and r.volume > 1e-4:
                print("  pin meets", c.label, "at", x, y, "(do not use this hole)")
# the lip interference the floor hole sees (diametral)
print("lip over hole", round(P.LIP_D - L.PIN_D, 2), "mm diametral; shaft in hole", round(L.PIN_D - P.SHAFT_D, 2), "clear")
# the slot splits both halves: two separate arms at z +4 and -4
for z in (4.0, -4.0, 7.5, -7.5):
    s = p & (bd.Pos(0, 0, z) * bd.Box(20, 20, 0.05))
    n = 0 if s is None else len(s.solids())
    if n != 2: ok = False; print("  not split at z", z, n)
# collar wholly under the mating plane, top flush
if abs(p.bounding_box().min.Z + P.HALF_L) > 1e-3 or not p.is_inside(bd.Vector(2.8, 0, -0.4)) or p.is_inside(bd.Vector(2.8, 0, 0.1)):
    ok = False; print("  collar not where expected")
print("ALL PASS" if ok else "FAILED")
