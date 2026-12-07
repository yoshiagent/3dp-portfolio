"""Checks for the OLED case. Run from oled/ with cadgen python."""
import sys
sys.path.insert(0, "src")
from cadgen import build123d as bd
import oled_case as C

s, l, mod = C.shell(), C.lid(), C.module_standin()
for n, p in (("shell", s), ("lid", l)):
    print(n, "valid", p.is_valid, "solids", len(p.solids()), "volume", round(p.volume, 1), p.bounding_box().size)
ok = all(p.is_valid and len(p.solids()) == 1 for p in (s, l))
v = (s & l); v = 0 if v is None else v.volume
print("shell / lid overlap", round(v, 4)); ok &= v < 1e-4
for c in mod.children:
    for n, p in (("shell", s), ("lid", l)):
        r = p & c
        if r is not None and r.volume > 1e-4:
            ok = False; print("  OVERLAP", c.label, "/", n, round(r.volume, 4))
ins = lambda p, pt: p.is_inside(bd.Vector(*pt))
# board clamped: shell posts touch its front, lid posts touch its back, at every hole
for xb, yb in C.HOLES:
    x, y = C.board_xy(xb, yb)
    r = C.POST_D / 2 - 0.2
    if not ins(s, (x + r, y, 0.05)) or not ins(l, (x + C.LID_POST_D / 2 - 0.2, y, -C.PCB_T - 0.05)):
        ok = False; print("  board not clamped at", xb, yb)
# window open over the whole dark area, glass behind the plate
xc, yc = C.board_xy(C.VIEW[0], C.VIEW[1])
for fx in (-0.48, 0, 0.48):
    for fy in (-0.48, 0, 0.48):
        if ins(s, (xc + fx * C.VIEW[2], yc + fy * C.VIEW[3], C.Z_TOP - 0.3)): ok = False; print("  window blocked", fx, fy)
# Dupont plug (10.2 x 2.5) passes the lid down to the header
xh, yh = C.board_xy(C.HEADER_XB, C.HEADER_YB)
for dx in (-5.0, 0, 5.0):
    for dy in (-1.2, 0, 1.2):
        if any(ins(l, (xh + dx, yh + dy, z)) for z in (C.Z_BACK + 0.1, C.Z_LID_IN - 0.1, -3.8)):
            ok = False; print("  Dupont path blocked", dx, dy)
# lid fits the opening with LID_FIT each side
bb = l.bounding_box()
print("lid", round(bb.size.X, 2), "x", round(bb.size.Y, 2), "opening", round(2 * C.IN_X, 2), "x", round(2 * C.IN_Y, 2))
print("outside", round(2 * C.OUT_X, 2), "x", round(2 * C.OUT_Y, 2), "x", round(C.Z_TOP - C.Z_BACK, 2))
print("ALL PASS" if ok else "FAILED")
