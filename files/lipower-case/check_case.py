"""Checks for the LipProtect case. Run from lipower_case/ with cadgen python."""
import itertools, sys
sys.path.insert(0, "src")
from cadgen import build123d as bd
import lipower_case as L

cov, base, mod = L.cover(), L.base(), L.board_standin()
print("cover valid", cov.is_valid, "solids", len(cov.solids()), "volume", round(cov.volume, 1), cov.bounding_box().size)
print("base  valid", base.is_valid, "solids", len(base.solids()), "volume", round(base.volume, 1), base.bounding_box().size)
ok = True
# 1. module parts vs case: only the switch levers, J2 / J4 pins and the JP front pins may pass through the cover
allowed = ("lever", "pin")
for c in mod.children:
    for name, part in (("cover", cov), ("base", base)):
        r = part & c
        v = 0 if r is None else r.volume
        if v > 1e-3:
            ok &= any(a in c.label for a in allowed) and False
            print(f"  OVERLAP {c.label} / {name}: {v:.3f}")
print("cover / base overlap", round((cov & base).volume if (cov & base) else 0, 4))
# 2. things that pass through the cover top plate must be in open holes: probe their axis
ins = lambda s, p: s.is_inside(bd.Vector(*p))
for c in mod.children:
    if "lever" in c.label or "pin" in c.label:
        bb = c.bounding_box(); x, y = bb.center().X, bb.center().Y
        open_ = all(not ins(cov, (x, y, z)) for z in (6.5, 7.0, 7.6))
        if bb.max.Z > L.FRONT_ROOM and not open_:
            ok = False; print("  BLOCKED in cover:", c.label, round(x, 1), round(y, 1))
# 3. JP pins into the base sockets, tips clear of the floor
for c in mod.children:
    if c.label.startswith("JP") and "pin" in c.label:
        bb = c.bounding_box(); x, y = bb.center().X, bb.center().Y
        if not all(not ins(base, (x, y, z)) for z in (-4.0, -6.0, -9.0, -11.4)):
            ok = False; print("  socket blocked", round(x, 1), round(y, 1))
# 4. Technic holes line up between cover and base (vertical) and are open
for x, y in [(s * 32.0, yy) for s in (1, -1) for yy in L.END_ROWS] + [(x, -12.0) for x in L.SIDE_COLS]:
    if not all(not ins(cov, (x, y, z)) for z in (0.5, 3.9, 7.3)) or not all(not ins(base, (x, y, z)) for z in (-15.3, -7.9, -0.5)):
        ok = False; print("  vertical hole blocked", x, y)
# 5. openings: USB / battery tunnels open from outside to the connector
for o, name in ((L.USB, "USB"), (L.BAT, "battery")):
    x, _ = L.board_xy(o["xb"], 0)
    for z in (0.5, 2.0, 4.5):
        if any(ins(cov, (x + dx, L.HALF_Y - t, z)) for dx in (-3, 0, 3) for t in (0.2, 1.0, 1.9)):
            ok = False; print("  opening blocked", name, z)
# 6. LEDs visible: windows open over them
for xb, yb in L.LEDS:
    x, y = L.board_xy(xb, yb)
    if ins(cov, (x, y, 7.0)): ok = False; print("  LED window blocked", xb)
print("ALL PASS" if ok else "FAILED")
